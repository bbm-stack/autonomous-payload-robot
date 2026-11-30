/*
 * ADR-1  Autonomous Delivery Robot  -  ESP32 firmware
 *
 *  Revision 4 hardware
 *    line sensors : 2 x FC-51 IR modules, digital output (pot-adjusted threshold), mounted side by
 *                   side at the front so the tape runs BETWEEN them. The gyro holds the robot
 *                   straight and the sensors steer it back towards the middle of the line.
 *    motors       : 2 x N20 12 V 600 rpm gear motors on a TB6612FNG, run from a 2-cell (7.4 V) pack.
 *                   The pack is below the motors' rating, so they run at about 60% of their rated
 *                   speed, and a little slower as the battery runs down.
 *    feedback     : no status light or buzzer; the dashboard shows state, errors and a log
 *
 *  Core 1 : taskControlLoop (priority 3)  motors, line sensors + steering, gyro heading, ultrasonic,
 *                                         battery, FSM, safety
 *           taskRFID        (priority 2)  RC522 polling + health check (sole user of SPI)
 *  Core 0 : taskNetworkLoop (priority 1)  WebSocket telemetry, heartbeat watchdog
 *           + AsyncTCP/AsyncWebServer (pinned to Core 0 via build flag)
 *
 *  Cross-core data: FreeRTOS queue (commands), spinlock-protected telemetry struct and map table,
 *  a few volatile flags (e-stop, heartbeat, joystick).
 *
 *  Conventions
 *    motor command    : -255..255 = share of the battery voltage at the motor (never more than MOTOR_VOLTS)
 *    yaw / turn angle : positive = clockwise (right turn)
 *    heading          : 0 = up/north on the map, 90 = right/east, clockwise. yawDeg is the gyro's
 *                       running estimate of it (not reset at tags); headingDeg is the map heading of
 *                       the line being driven.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <SPI.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <MFRC522.h>
#include <driver/gpio.h>
#include <math.h>

// ============================================================================
//  CONFIG
// ============================================================================
static const char *AP_SSID = "ADR-1";
static const char *AP_PASS = "adr12345";           // >= 8 chars, change it

// ---- Pins -------------------------------------------------------------------
//  Strapping pins (read once at reset) still in use, and why each is safe:
//    GPIO5  RC522 SS       - default VSPI CS, idles HIGH as the strap wants
//    GPIO15 TB6612 STBY    - may go HIGH during boot, but PWMA/PWMB are pulled low inside the
//                            TB6612, so the motors are in brake and cannot move.
//  GPIO12 is a strapping pin (HIGH at reset = 1.8 V flash = no boot) and is left unused.
//  (BIN2 on GPIO12 also works, thanks to the TB6612's internal pull-down, if you wired it that
//  way for revision 2: just set PIN_BIN2 = 12.)
//  GPIO16/17 are free on WROOM-32 modules (esp32dev). On a WROVER module they belong to PSRAM.
//  Spare: GPIO32 (in/out), GPIO36, 39 (input only), GPIO2 and GPIO12 (strapping pins: only use them
//  for something that can't pull them HIGH at reset; GPIO2 also drives the DevKit's on-board LED).
//  GPIO0 is the BOOT button, GPIO1/3 are USB serial.
constexpr uint8_t PIN_STBY = 15;
constexpr uint8_t PIN_PWMA = 16, PIN_AIN1 = 26, PIN_AIN2 = 27;   // driver channel A (see SWAP_MOTORS)
constexpr uint8_t PIN_PWMB = 17, PIN_BIN1 = 14, PIN_BIN2 = 4;    // driver channel B
constexpr uint8_t PIN_RFID_SS = 5;                               // SCK18 MISO19 MOSI23, RST -> 3V3
constexpr uint8_t PIN_SCK = 18, PIN_MISO = 19, PIN_MOSI = 23;
// FC-51 "OUT" pins. Power both FC-51s from 3.3 V: their output has a pull-up to their own VCC, and
// the ESP32 inputs must not see 5 V. The FC-51 boards have their own pull-ups, so none is needed.
// LEFT/RIGHT as seen from behind the robot looking forward. If the dashboard shows the boxes the
// wrong way round, swap the two numbers.
constexpr uint8_t PIN_LINE_L = 34;                               // input-only pin
constexpr uint8_t PIN_LINE_R = 33;
constexpr uint8_t PIN_VBAT = 35;                                 // ADC1 (ADC2 stops working once WiFi is on)
constexpr uint8_t PIN_TRIG = 25, PIN_ECHO = 13;                  // Echo through 5V->3.3V divider!
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;

// ---- Motors ----
constexpr int PWM_FREQ = 20000, PWM_RES = 8, CH_A = 0, CH_B = 1;
constexpr int MAX_PWM = 255;                  // command range; 255 = full battery voltage (capped at MOTOR_VOLTS)
constexpr float MOTOR_VOLTS = 12.0f;          // rated motor voltage. Duty is scaled by MOTOR_VOLTS / battery when the
                                              // battery is higher than that. With 12 V motors on a 2-cell pack it never
                                              // is, so the scale is always 1. (For 6 V motors set 6.0: then a full
                                              // 8.4 V pack can't over-volt them.)
// Motor wiring on this robot, checked in manual mode: forward/back came out reversed while turning
// was correct. That combination means driver channel A runs the RIGHT wheel and channel B the LEFT,
// with both motors reversed (the motors treated the back of the robot as the front). These settings
// undo that in software, so no rewiring is needed. Check: joystick forward -> the robot drives
// towards its line sensors; joystick right -> it turns clockwise seen from above.
//   forward right but turning reversed     -> set SWAP_MOTORS to the opposite value
//   one wheel turns the wrong way          -> flip that wheel's INVERT_ setting
constexpr bool SWAP_MOTORS = true;            // true: channel A = right wheel, channel B = left wheel
constexpr bool INVERT_LEFT = true, INVERT_RIGHT = true;     // true: that wheel's motor runs reversed

// ---- Line sensing (two FC-51s, digital) ----
// An FC-51 pulls OUT LOW when it sees reflected IR (its little LED lights): white floor -> LOW,
// matte black line -> HIGH. For a light line on a dark floor, set LINE_LEVEL = LOW.
// The two sensors sit side by side at the front with the tape running between them: each sensor
// sits outside one edge of the tape, so normally neither sees the line. Left sensor sees it -> the
// robot has drifted right -> steer left, and so on.
constexpr int LINE_LEVEL = HIGH;              // OUT level that means "this sensor is over the line"
// MEASURE THESE ON YOUR ROBOT. The weave and the line-end timing are worked out from them.
constexpr float SENSOR_AHEAD_CM = 16.0f;      // wheel axle (line through both wheel centres) to the sensing spots
constexpr float SENSOR_GAP_CM = 5.0f;         // centre of the left sensing spot to centre of the right one
constexpr float TAPE_WIDTH_CM = 1.9f;         // width of the line
constexpr float WHEEL_D_CM = 4.3f;            // wheel diameter (only used to estimate the robot's speed)
constexpr float MOTOR_RPM = 600.0f;           // motor no-load speed at MOTOR_VOLTS
constexpr float SEARCH_RATE = 80.0f;          // deg/s heading sweep while searching for the line
constexpr float SEARCH_MAX_DEG = 30.0f;       // ONLY when the line is lost: the search sweep swings the aim up to
                                              // this far either side of the line's heading to find it again
constexpr float TRACK_MAX_DEG = 10.0f;        // while a sensor sees the line, or it is between them, the aim stays
                                              // within this of the line's heading (so no big swings while the
                                              // line is in view, and side branches can't pull the robot in)
constexpr float KEEP_UP_DEG = 4.0f;           // the aim only keeps swinging while the robot is within this of it
                                              // (stops it winding up while slow motors are still turning)
constexpr float LINE_END_EXTRA_CM = 8.0f;     // after the line ends, drive straight this much further than
                                              // SENSOR_AHEAD_CM before searching (room for the tag to be read)
constexpr uint32_t SEARCH_TIME_MS = 1100;     // then sweep this long before giving up with LINE_LOST
constexpr float DRIFT_GAIN = 0.5f;            // share of the measured gyro drift removed at each tag
constexpr int BANG_PWM = 25;                  // steering used only if the gyro is not working
constexpr int TEST_PWM = 75;                  // spin speed for the line-sensor test

// ---- Turning ----
// Turns at nodes (executeGyroTurn). The robot is driven at a wanted TURNING SPEED, measured by the
// gyro, not at a fixed power: the power rises until the robot really turns, however much the motors
// need (spinning on the spot takes far more than driving straight), and falls as it slows near the
// new heading. So turns work with weak motors, a heavy body or a low battery.
constexpr float TURN_TOL_DEG = 2.0f;          // finished when within this of the new heading
constexpr float TURN_RATE_MAX = 90.0f;        // deg/s wanted while far from the new heading
constexpr float TURN_RATE_MIN = 20.0f;        // deg/s wanted for the last few degrees
constexpr float TURN_RATE_KP = 3.0f;          // wanted deg/s per degree still to go (30 deg to go -> 90 deg/s)
constexpr int TURN_START_PWM = 90;            // power a turn starts with
constexpr int TURN_MAX_PWM = 230;             // most power a turn may use (manual mode uses up to 180)
constexpr float TURN_PWM_RATE = 5.0f;         // power change per second for each deg/s too slow or too fast
constexpr int TURN_TIMEOUT_MS = 6000;         // a 180 deg turn that hasn't finished by then -> TURN_FAIL
constexpr float GYRO_Z_SIGN = -1.0f;          // MPU +Z is CCW seen from above -> -1 gives CW-positive
constexpr float GYRO_LSB = 32.8f;             // +-1000 deg/s range (fast N20 spins can pass 500 deg/s)

// ---- Safety ----
constexpr float STOP_DIST_CM = 15.0f, RESUME_DIST_CM = 25.0f;
constexpr bool AUTO_RESUME_AFTER_OBSTACLE = true;
constexpr bool STOP_ON_LINK_LOSS_AUTO = false;   // spec: heartbeat loss stops MANUAL; set true to stop autonomous runs too
constexpr uint32_t HB_TIMEOUT_MS = 1500;         // browser pings every 500 ms
constexpr uint32_t MANUAL_TIMEOUT_MS = 600;
// Battery: measured on GPIO35 through a divider from the battery's + terminal (BEFORE the buck
// converter): 20k from battery + to GPIO35, 10k from GPIO35 to GND. Off by default: without the
// divider GPIO35 floats, and a floating pin can read noise that trips the battery-critical stop.
constexpr bool BATTERY_SENSE = false;            // true only if the divider is fitted
constexpr float VBAT_RATIO = 3.0f;               // (top + bottom) / bottom = (20k + 10k) / 10k. Other resistors: change this
constexpr float VBAT_CAL = 1.0f;                 // trim: multimeter reading / reading on the serial monitor
constexpr int BATT_CELLS = 2;                    // Li-ion cells in series: 2 = 7.4 V pack (8.4 V full)
constexpr float VBAT_PRESENT = 1.5f;             // below this the divider reads nothing: not wired, or USB power only
constexpr float VBAT_LOW = 3.3f * BATT_CELLS, VBAT_CRIT = 3.0f * BATT_CELLS;   // 6.6 V / 6.0 V for 2 cells
constexpr float VBAT_ASSUMED = 3.7f * BATT_CELLS;   // volts assumed for the speed estimate when not measured (7.4 V)

// ---- Timing / misc ----
constexpr uint32_t CONTROL_PERIOD_MS = 10;
constexpr uint32_t RFID_POLL_MS = 15;
constexpr uint32_t RFID_CHECK_MS = 1000;         // RC522 health check / auto re-init period
constexpr uint32_t US_PERIOD_MS = 60;            // ultrasonic ping period
constexpr uint32_t ECHO_MAX_US = 8000;           // ~1.37 m; longer echoes count as "clear"
constexpr uint32_t NODE_DWELL_MS = 600;
constexpr uint32_t NODE_CREEP_MS = 0;            // roll on after tag read so the axle sits over the tag
constexpr int CREEP_PWM = 50;
constexpr int MANUAL_MAX_PWM = 180;
constexpr int MAX_ROUTE = 32, MAX_NODES = 32;
constexpr size_t MAP_MAX_BYTES = 8192;
constexpr size_t WS_RX_MAX = 2048;

// ============================================================================
//  TYPES / SHARED STATE
// ============================================================================
enum State : uint8_t { ST_IDLE, ST_NAVIGATING, ST_NODE_ARRIVED, ST_MANUAL, ST_ESTOP };
static const char *STATE_NAMES[] = {"IDLE", "NAVIGATING", "NODE_ARRIVED", "MANUAL_OVERRIDE", "EMERGENCY_STOP"};

enum CmdType : uint8_t { C_FORWARD, C_LEFT, C_RIGHT, C_AROUND, C_STOP };
struct RouteCmd { CmdType type; char uid[21]; };

enum MsgType : uint8_t { M_ROUTE, M_CANCEL, M_RESET, M_ESTOP, M_SENSORTEST, M_GYROCAL, M_TUNE, M_MANUAL, M_HEADING };
struct CtlMsg {
  MsgType type;
  float kh, es, er; int speed;   // tuning: steer gain, step, swing rate, base speed
  bool flag; int value;
  uint8_t routeLen;
  RouteCmd route[MAX_ROUTE];
};

struct Telemetry {
  uint8_t state; char uid[21]; char err[20];
  float bat, dist, yaw, edge; int heading, step, steps;
  uint8_t lineBits;               // bit 0 = left sensor sees the line, bit 1 = right
  uint8_t sensFail;               // line-sensor test: bit 0 = left failed, bit 1 = right failed
  bool sensTested, lowBat, rfidOk, gyroOk;
  uint32_t arr, legMs;            // node-arrival counter and duration of the last FORWARD leg (teach mode)
};

static QueueHandle_t g_queue;
static portMUX_TYPE g_telMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE g_rfidMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE g_mapMux = portMUX_INITIALIZER_UNLOCKED;   // map table is rewritten by teach-mode saves
static Telemetry g_tel;

static volatile bool g_estopReq = false;
static volatile bool g_linkLost = true;
static volatile uint32_t g_lastHeartbeat = 0;
static volatile bool g_manualOn = false;
static volatile int g_manL = 0, g_manR = 0;
static volatile uint32_t g_lastJoyMs = 0;

static char g_rfidUid[21] = "";
static volatile uint32_t g_rfidSeq = 0;
static uint32_t g_rfidSeqSeen = 0;
static volatile bool g_rfidOk = false;

// Steering tuning (see lineFollowStep), shared: written only by the control task.
//   g_kh       steer gain: wheel-speed difference (command units) per degree of heading error
//   g_edgeStep how far (deg) the aim jumps the moment a sensor sees the line
//   g_edgeRate how fast (deg/s) the aim keeps swinging while that sensor still sees it
static volatile float g_kh = 5.0f, g_edgeStep = 3.0f, g_edgeRate = 8.0f;
static volatile int g_base = 85;

// map table (written by loadMapConfig, read by telemetry; guarded by g_mapMux)
struct MapNode { char id[12]; char uid[21]; };
static MapNode g_nodes[MAX_NODES];
static int g_nodeCount = 0;

// ultrasonic echo timing, written by the echo interrupt
static volatile uint32_t g_echoRiseUs = 0, g_echoWidthUs = 0;
static volatile bool g_echoDone = false;

// ============================================================================
//  OBJECTS
// ============================================================================
static MFRC522 rfid(PIN_RFID_SS, MFRC522::UNUSED_PIN);
static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static Preferences prefs;

// control-task-owned state
static State state = ST_IDLE;
static uint32_t stateSince = 0;
static RouteCmd route[MAX_ROUTE];
static uint8_t routeLen = 0, routeIdx = 0;
static char curUid[21] = "";
static int headingDeg = 0;
static char errCode[20] = "";
static bool resumeAfterObstacle = false;
static uint32_t clearSince = 0;

static float yawDeg = 0, gyroBiasLsb = 0;
static uint32_t gyroLastMicros = 0;
static bool gyroOk = false;

static uint8_t g_lineBits = 0;              // bit 0 = left sensor sees the line, bit 1 = right
static bool g_sensTested = false;           // line-sensor test has run since boot
static uint8_t g_sensFail = 0;              // result of the last test (bit 0 = left, bit 1 = right failed)
static float edgeTarget = 0;                // wanted heading, degrees either side of the line's heading
static float edgeI = 0;                     // the slowly swinging part of edgeTarget
static int lastDir = -1;                    // last correction: -1 = steered left, +1 = right
// Worked out at boot from the sensor geometry in CONFIG by applySensorGeometry() (the simulator
// calls it with its own robot's numbers). Not constants, so the simulator can try other values.
static float g_aheadCm = SENSOR_AHEAD_CM;
static float IDLE_MAX_DEG = 6.0f;           // furthest the start-of-leg weave turns (deg)
static float IDLE_RATE = 12.0f;             // how fast that weave builds up (deg/s)
static float WEAVE_MS = 200.0f;             // after a sensor loses the line, keep turning this long, then hold
static float RELAVG_S = 1.5f;               // averaging time for relAvg (s)
static void applySensorGeometry(float aheadCm, float gapCm, float tapeCm) {
  g_aheadCm = aheadCm;
  // How far the robot must turn to swing a sensor across the gap between the tape edge and the
  // sensing spot: gap / distance ahead, in degrees (25 mm sensors 6 cm ahead: 6 deg; 5 cm, 16 cm: 11).
  IDLE_MAX_DEG = fminf(7.0f, fmaxf(3.0f, 57.3f * (gapCm - tapeCm) / aheadCm));
  IDLE_RATE = 2.0f * IDLE_MAX_DEG;
}
static float relAvg = 0;                    // the robot's average heading relative to the map line while it
                                            // follows the line (deg): the line's real direction on the gyro
static uint32_t seenMs = 0;                 // how long a sensor has seen the line on this leg, in total
static uint32_t noneSince = 0;              // when both sensors last lost the line (0 = a sensor sees it)
static uint32_t lastEdgeMs = 0;             // time of the previous line-following step
static int searchDir = 1;                   // sweep direction while searching for the line
static bool searching = false;
static float driftSum = 0; static int driftN = 0;   // mean heading error along a leg = gyro drift

static float g_dist = -1, g_batV = 0;
static bool g_batterySense = BATTERY_SENSE;  // (a variable so the simulator can test both cases)
static float g_motorScale = 1.0f;           // MOTOR_VOLTS / battery volts (assumes a full pack with no reading)
static int obsCnt = 0;
static uint32_t lastUs = 0, lastBat = 0;

static uint32_t legStartMs = 0, g_legMs = 0, g_arrivals = 0, pauseStartMs = 0;

// prototypes
static void setState(State s);
static void failRoute(const char *code);
static void triggerEstop(const char *reason, bool autoResume);
static void updateTelemetry();
float readGyroYaw();

// Wraps an angle into -180..180 degrees.
static inline float wrap180(float a) { a = fmodf(a + 180.0f, 360.0f); if (a < 0) a += 360.0f; return a - 180.0f; }

// Wrap-safe "has this much time passed" test. A timestamp written by the other core can be a few
// ms newer than our own "now"; plain unsigned subtraction then wraps to ~4 billion and reads as a
// timeout.
static inline bool elapsed(uint32_t now, uint32_t since, uint32_t ms) { return (int32_t)(now - since) > (int32_t)ms; }

// Blocking steps (turns, the sensor test) would otherwise freeze the telemetry, so the dashboard
// would see a stale "IDLE" during a turn. Call this from any loop that holds the control task for
// more than a few ms.
static void serviceWhileBlocked() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last >= 50) { last = now; updateTelemetry(); }
}

// ============================================================================
//  CORE 1 : MOTORS
// ============================================================================
static void pwmInit(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, PWM_FREQ, PWM_RES, ch);
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
#endif
}
static void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}
static void motorsEnable(bool en) { digitalWrite(PIN_STBY, en ? HIGH : LOW); }

static void stopMotors() {                    // short brake (IN1 = IN2 = HIGH)
  digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
  digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
  pwmWrite(PIN_PWMA, CH_A, 0); pwmWrite(PIN_PWMB, CH_B, 0);
}

void initMotors() {
  uint8_t outs[] = {PIN_STBY, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2};
  for (uint8_t p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmInit(PIN_PWMA, CH_A);
  pwmInit(PIN_PWMB, CH_B);
  stopMotors();
  motorsEnable(true);
}

// Battery compensation: never more than MOTOR_VOLTS at the motor (only matters for motors rated
// below the battery). With no battery reading, assume a FULL pack, so the motors are never over-volted.
static void updateMotorScale() {
  float v = (g_batV > VBAT_PRESENT) ? g_batV : 4.2f * BATT_CELLS;
  g_motorScale = fminf(1.0f, MOTOR_VOLTS / v);
}

static void driveMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, uint8_t ch, int speed, bool inv) {
  if (inv) speed = -speed;
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); }   // brake
  pwmWrite(pwmPin, ch, (uint32_t)lroundf(abs(speed) * g_motorScale));
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  if (SWAP_MOTORS) {                          // channel A drives the right wheel, B the left
    driveMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_A, rightSpeed, INVERT_RIGHT);
    driveMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_B, leftSpeed, INVERT_LEFT);
  } else {                                    // channel A drives the left wheel, B the right
    driveMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_A, leftSpeed, INVERT_LEFT);
    driveMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_B, rightSpeed, INVERT_RIGHT);
  }
}

void emergencyStop() {                        // brake, then cut the H-bridge via STBY
  stopMotors();
  motorsEnable(false);
}

// ============================================================================
//  CORE 1 : SENSORS
// ============================================================================
constexpr uint8_t MPU_ADDR = 0x68;
static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool mpuReadGzRaw(int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read(), lo = Wire.read();
  gz = (int16_t)((hi << 8) | lo);
  return true;
}

static bool calibrateGyroBias() {
  double sum = 0; int n = 0; int16_t raw;
  for (int i = 0; i < 400; i++) {
    if (mpuReadGzRaw(raw)) { sum += raw; n++; }
    delay(2);
  }
  if (n < 200) return false;
  gyroBiasLsb = (float)(sum / n);
  return true;
}

// The ultrasonic echo is timed by an interrupt instead of pulseIn(), which would block the control
// loop for up to 8 ms every 60 ms.
static void IRAM_ATTR echoISR() {
  uint32_t t = micros();
  if (gpio_get_level((gpio_num_t)PIN_ECHO)) g_echoRiseUs = t;
  else if (g_echoRiseUs) { g_echoWidthUs = t - g_echoRiseUs; g_echoDone = true; }
}

// RC522 settings in one place so they can be re-applied after the chip resets itself
// (motor noise / supply dips commonly reset or wedge an RC522).
static void rfidConfigure() {
  rfid.PCD_Init();
  rfid.PCD_SetAntennaGain(rfid.RxGain_max);
  rfid.PCD_WriteRegister(MFRC522::TReloadRegH, 0x00);   // timeout 0x80 x 25 us = ~3.2 ms (default 25 ms)
  rfid.PCD_WriteRegister(MFRC522::TReloadRegL, 0x80);   // so a poll with no tag doesn't stall
}
static bool rfidHealthy() {
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  if (v == 0x00 || v == 0xFF) return false;                              // not answering
  if (rfid.PCD_ReadRegister(MFRC522::TReloadRegL) != 0x80) return false; // chip reset to defaults
  return (rfid.PCD_ReadRegister(MFRC522::TxControlReg) & 0x03) == 0x03;  // antenna on
}

void initSensors() {
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoISR, CHANGE);
  pinMode(PIN_LINE_L, INPUT);                     // the FC-51 boards have their own pull-ups
  pinMode(PIN_LINE_R, INPUT);

  analogReadResolution(12);                       // battery is the only analog input
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);

  // I2C / gyro
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  gyroOk = mpuWrite(0x6B, 0x01);               // wake + use the gyro PLL clock (less drift than the internal one)
  if (gyroOk) { mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x10); gyroOk = calibrateGyroBias(); }   // DLPF 44 Hz, +-1000 dps
  Serial.printf("MPU-6050: %s\n", gyroOk ? "OK" : "NOT FOUND");

  // SPI / RFID
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_RFID_SS);
  rfidConfigure();
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  g_rfidOk = rfidHealthy();
  Serial.printf("RC522 version 0x%02X: %s\n", v, g_rfidOk ? "OK" : "NOT FOUND");
}

// Reads one FC-51: true = over the line. The pin is read three times back to back and the majority
// wins, which rejects the brief chatter an FC-51 comparator can produce right at an edge.
static bool readOneLineSensor(uint8_t pin) {
  int votes = 0;
  for (int k = 0; k < 3; k++) votes += (digitalRead(pin) == LINE_LEVEL);
  return votes >= 2;
}
// Reads both sensors: bit 0 = left sees the line, bit 1 = right.
uint8_t readLineSensors() {
  g_lineBits = (readOneLineSensor(PIN_LINE_L) ? 1 : 0) | (readOneLineSensor(PIN_LINE_R) ? 2 : 0);
  return g_lineBits;
}

// Line-sensor test. The FC-51 threshold is set by the potentiometer on its board, so there is nothing
// to calibrate in software. Instead the robot sweeps across the line and checks that each sensor saw
// both the line and the floor. Returns a bit per failed sensor (bit 0 = left, bit 1 = right),
// 0 = both passed, 0xFF = stopped by an e-stop.
uint8_t testLineSensors() {                   // robot must be sitting centred on the line
  uint8_t sawLine = 0, sawFloor = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2600) {
    if (g_estopReq) { stopMotors(); return 0xFF; }
    uint32_t ph = millis() - t0;
    int dir = (ph < 650) ? 1 : (ph < 1950) ? -1 : 1;     // right, left (twice as long), right = back to start
    setMotorSpeeds(dir * TEST_PWM, -dir * TEST_PWM);
    uint8_t b = readLineSensors();
    sawLine |= b; sawFloor |= (uint8_t)(~b) & 3;
    if (gyroOk) readGyroYaw();                  // keep the heading up to date while spinning
    serviceWhileBlocked();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  stopMotors();
  return (uint8_t)(~(sawLine & sawFloor)) & 3;
}

// Clears the line-following memory at the start of a leg.
static void resetLineFollow() {
  edgeTarget = 0; edgeI = 0; lastDir = -1; noneSince = 0; seenMs = 0; relAvg = 0; lastEdgeMs = 0; searching = false; searchDir = -1;
}

// Returns the distance from the PREVIOUS ping (cm, or -1 = nothing in range), then fires the next one.
float readUltrasonicDistance() {
  float d = -1;
  if (g_echoDone) {
    uint32_t w = g_echoWidthUs;
    if (w > 0 && w < ECHO_MAX_US) d = w * 0.0343f / 2.0f;
  }
  g_echoDone = false; g_echoRiseUs = 0;
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  return d;
}

bool readRFIDTag(char *tagID) {               // tagID >= 21 bytes
  if (!rfid.PICC_IsNewCardPresent()) return false;
  if (!rfid.PICC_ReadCardSerial()) return false;
  size_t n = 0;
  tagID[0] = 0;
  for (byte i = 0; i < rfid.uid.size && n < 20; i++) n += sprintf(tagID + n, "%02X", rfid.uid.uidByte[i]);
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  return n > 0;
}

// State of charge from voltage, using a typical Li-ion discharge curve per cell (resting voltage).
// Returns -1 when there is no reading (divider not wired, or no battery). Under load the voltage
// sags a little, so the percentage dips while the motors run and recovers when they stop.
int batteryPercent(float v) {
  if (v <= VBAT_PRESENT) return -1;
  static const float cellV[] = {3.30f, 3.50f, 3.60f, 3.70f, 3.75f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f};
  static const float pct[]   = {0,     4,     8,     18,    30,    42,    62,    78,    90,    100};
  float c = v / BATT_CELLS;
  if (c <= cellV[0]) return 0;
  for (int i = 1; i < 10; i++)
    if (c <= cellV[i]) return (int)lroundf(pct[i - 1] + (pct[i] - pct[i - 1]) * (c - cellV[i - 1]) / (cellV[i] - cellV[i - 1]));
  return 100;
}

float readBatteryVoltage() {
  if (!g_batterySense) return 0;                // not measured: no low-battery warning or stop
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_VBAT);
  return (mv / 16000.0f) * VBAT_RATIO * VBAT_CAL;
}

float readGyroYaw() {                         // integrates Z rate -> yawDeg (CW positive)
  int16_t raw;
  uint32_t now = micros();
  float dt = (now - gyroLastMicros) * 1e-6f;
  gyroLastMicros = now;
  if (!mpuReadGzRaw(raw)) return yawDeg;
  float rate = ((raw - gyroBiasLsb) / GYRO_LSB) * GYRO_Z_SIGN;
  if (fabsf(rate) < 0.15f) rate = 0;
  if (dt > 0 && dt < 0.1f) yawDeg += rate * dt;
  return yawDeg;
}

// Turns on the spot until yawDeg reaches targetYaw (same running frame as yawDeg, not wrapped).
// Speed control: the wanted turning speed is TURN_RATE_KP x degrees still to go, between
// TURN_RATE_MIN and TURN_RATE_MAX. The power goes up while the robot turns slower than that and
// down while it turns faster. A turn starts at TURN_START_PWM, or at the power the last turn needed
// to get going, so it doesn't sit still while the power builds up.
static int g_turnPwm = TURN_START_PWM;        // power that got the last turn moving
bool executeGyroTurn(float targetYaw) {
  if (!gyroOk) return false;
  uint32_t t0 = millis(), last = t0; int settled = 0;
  float pwm = (float)g_turnPwm, rate = 0, prevYaw = readGyroYaw();
  bool moving = false;
  while (millis() - t0 < (uint32_t)TURN_TIMEOUT_MS) {
    if (g_estopReq) { stopMotors(); return false; }
    readGyroYaw();
    uint32_t now = millis();
    float dt = (now - last) * 1e-3f;
    if (dt >= 0.01f) {                        // measure the turning speed every 10 ms, smoothed
      float r = (yawDeg - prevYaw) / dt;
      rate += (r - rate) * 0.4f;
      prevYaw = yawDeg; last = now;
    }
    float err = targetYaw - yawDeg;
    if (fabsf(err) < TURN_TOL_DEG) {
      stopMotors();
      if (++settled >= 6) return true;
    } else {
      settled = 0;
      int dir = err > 0 ? 1 : -1;
      float want = constrain(TURN_RATE_KP * fabsf(err), TURN_RATE_MIN, TURN_RATE_MAX);
      float got = rate * dir;                 // turning speed towards the target (negative = wrong way)
      if (dt >= 0.01f) pwm = constrain(pwm + TURN_PWM_RATE * (want - got) * dt, 0.0f, (float)TURN_MAX_PWM);
      if (!moving && got > 0.5f * TURN_RATE_MIN) { moving = true; g_turnPwm = constrain((int)pwm, TURN_START_PWM, TURN_MAX_PWM); }
      setMotorSpeeds(dir * (int)pwm, -dir * (int)pwm);   // right turn: left wheel forward, right wheel back
    }
    serviceWhileBlocked();                    // dashboard keeps getting live state and yaw
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  stopMotors();
  return false;
}

// ============================================================================
//  PERSISTENCE
// ============================================================================
// Bump PREFS_VERSION whenever the meaning of saved settings changes. Version 5 = two FC-51s:
// the analog calibration ("irmin"/"irmax") and PID values ("kp"/"ki"/"kd") of older firmware are
// meaningless. Version 6 = 12 V 600 rpm motors on 7.4 V: the same speed number now drives the robot
// slower, so the saved speed is reset to the new default (85). All are wiped once, on the first boot.
constexpr uint8_t PREFS_VERSION = 6;
static void loadPrefs() {
  prefs.begin("adr", false);
  if (prefs.getUChar("ver", 0) != PREFS_VERSION) {
    prefs.clear();
    prefs.putUChar("ver", PREFS_VERSION);
    Serial.println("Saved settings were from older hardware: reset to defaults");
  }
  g_kh = prefs.getFloat("kh", g_kh);
  g_edgeStep = prefs.getFloat("es", g_edgeStep);
  g_edgeRate = prefs.getFloat("er", g_edgeRate);
  g_base = prefs.getInt("base", g_base);
}

// ============================================================================
//  CORE 1 : FSM
// ============================================================================
static void setState(State s) { state = s; stateSince = millis(); }

static void failRoute(const char *code) {
  stopMotors();
  strlcpy(errCode, code, sizeof(errCode));
  routeLen = 0; routeIdx = 0; legStartMs = 0;
  setState(ST_IDLE);
}

static void triggerEstop(const char *reason, bool autoResume) {
  emergencyStop();
  strlcpy(errCode, reason, sizeof(errCode));
  resumeAfterObstacle = autoResume;
  clearSince = 0;
  pauseStartMs = millis();
  g_manualOn = false;
  setState(ST_ESTOP);
}

// Rough robot speed (cm/s) for a motor command: the voltage at the motor as a share of MOTOR_VOLTS,
// less about 8% that only overcomes friction, times the wheel's surface speed with about 15% lost
// under load. Uses the measured battery voltage, or VBAT_ASSUMED.
static float estSpeedCms(int cmd) {
  float vb = (g_batV > VBAT_PRESENT) ? g_batV : VBAT_ASSUMED;
  float share = cmd / (float)MAX_PWM * fminf(vb, MOTOR_VOLTS) / MOTOR_VOLTS;
  float frac = fmaxf(0.0f, (share - 0.08f) / 0.92f);
  return frac * MOTOR_RPM / 60.0f * 3.1416f * WHEEL_D_CM * 0.85f;
}
// How long both sensors may see nothing before the robot starts searching: the time to drive
// SENSOR_AHEAD_CM + LINE_END_EXTRA_CM, allowing for the robot being 30% slower than estimated.
static uint32_t lineSearchMs() {
  float v = fmaxf(3.0f, 0.7f * estSpeedCms(g_base));
  return (uint32_t)fmaxf(WEAVE_MS + 200.0f, 1000.0f * (g_aheadCm + LINE_END_EXTRA_CM) / v);
}

// One step of gyro-guided line following with two sensors, run every 10 ms.
// Returns false when the line is lost.
//
//  The two sensors sit outside the two edges of the tape, so normally neither sees it.
//  The gyro holds the robot on a wanted heading: the map heading of this line (headingDeg) plus
//  edgeTarget (the "aim"). The sensors set the aim:
//    left sees the line  -> the robot has drifted right of it -> aim left
//    right sees the line -> aim right
//    both see it         -> a junction or crossing line: hold the aim
//    neither             -> the line is between them: keep turning the way of the last correction
//                           for WEAVE_MS, then drive straight along the line's real direction
//                           (relAvg, the average heading while following it) until a sensor
//                           touches the tape again.
//  The aim jumps by g_edgeStep as soon as a sensor sees the line (a quick turn-round) and keeps
//  swinging at g_edgeRate deg/s while it still sees it (which soaks up a steady lean, e.g. from
//  unequal motors), but only while the robot keeps up with it: if the motors are slow to turn the
//  robot (e.g. starting off from a node), the aim waits instead of winding up. While the line is in
//  view the aim stays within +-TRACK_MAX_DEG, which also stops the robot being pulled into a side
//  branch. Only when the line is LOST does the search sweep swing it up to +-SEARCH_MAX_DEG.
//  Holding straight is also what gets the robot to the tag at a corner: the tape stops at the node,
//  so the sensors run off its end SENSOR_AHEAD_CM before the axle (and the RFID reader) reach the
//  tag. Until the line has been seen on this leg (just after a turn), the robot weaves, building up
//  to IDLE_MAX_DEG, instead of holding, so it finds the line even if it starts beside it.
//  If neither sensor sees the line for lineSearchMs() (the time to drive SENSOR_AHEAD_CM +
//  LINE_END_EXTRA_CM), the robot slows to half speed and sweeps its aim left and right until a
//  sensor finds it, and gives up with LINE_LOST SEARCH_TIME_MS later.
static bool lineFollowStep(uint32_t now) {
  uint8_t b = readLineSensors();
  bool L = b & 1, R = b & 2;
  if (L || R) { noneSince = 0; searching = false; }
  else {
    if (noneSince == 0) noneSince = now;
    if (elapsed(now, noneSince, lineSearchMs() + SEARCH_TIME_MS)) return false;
  }

  int dir;                                           // -1 = steer left, +1 = steer right, 0 = hold
  if (L && !R) dir = lastDir = -1;
  else if (R && !L) dir = lastDir = 1;
  else if (L && R) dir = 0;
  else dir = lastDir;

  if (!gyroOk) {                                     // fallback: plain two-sensor steering
    int s = (L || R) ? dir * BANG_PWM : (now - noneSince < (uint32_t)WEAVE_MS) ? dir * BANG_PWM / 2 : 0;
    setMotorSpeeds(g_base + s, g_base - s);
    return true;
  }
  float dt = lastEdgeMs ? (now - lastEdgeMs) * 1e-3f : 0;
  if (dt > 0.1f) dt = 0.1f;                          // after a pause, don't jump
  lastEdgeMs = now;
  if (L || R) seenMs += (uint32_t)(dt * 1000.0f);
  float rel = wrap180(yawDeg - (float)headingDeg);  // robot heading relative to the line: + = angled right

  if (!L && !R && elapsed(now, noneSince, lineSearchMs())) {     // LOST: only now sweep wide to find it
    if (!searching) { searching = true; searchDir = lastDir; }
    edgeTarget += searchDir * SEARCH_RATE * dt;
    if (fabsf(edgeTarget) >= SEARCH_MAX_DEG) { edgeTarget = constrain(edgeTarget, -SEARCH_MAX_DEG, SEARCH_MAX_DEG); searchDir = -searchDir; }
  } else if (L || R) {                               // a sensor sees the line: quick step + slow swing, kept small
    float lim = TRACK_MAX_DEG - g_edgeStep;
    bool keepingUp = fabsf(edgeTarget - rel) < KEEP_UP_DEG;   // the robot has actually turned to the current aim
    if (dir != 0 && keepingUp) edgeI = constrain(edgeI + dir * g_edgeRate * dt, -lim, lim);
    edgeTarget = constrain(edgeI + dir * g_edgeStep, -TRACK_MAX_DEG, TRACK_MAX_DEG);
  } else if (seenMs < 150 || now - noneSince < (uint32_t)WEAVE_MS) {  // line between the sensors: keep turning gently
    float t = (now - noneSince) * 1e-3f;
    edgeTarget = constrain(edgeI + lastDir * fminf(IDLE_MAX_DEG, IDLE_RATE * t), -TRACK_MAX_DEG, TRACK_MAX_DEG);
  } else {                                           // still nothing: most likely the line has ended ahead
    edgeTarget = constrain(relAvg, -TRACK_MAX_DEG, TRACK_MAX_DEG);   // of the node (sensors are past it), so drive
  }                                                  // straight along the line's heading on the gyro
  bool holding = !L && !R && !searching && seenMs >= 150 && now - noneSince >= (uint32_t)WEAVE_MS;
  if (!searching && !holding)                        // following the line: its average heading is the line's
    relAvg += (rel - relAvg) * fminf(1.0f, dt / RELAVG_S);
  // yawDeg is read every control loop (taskControlLoop), so it is current here
  int base = searching ? g_base / 2 : g_base;        // half speed while searching
  float out = g_kh * (edgeTarget - rel);             // positive = steer right
  setMotorSpeeds((int)(base + out), (int)(base - out));
  return true;
}

static void navigateStep(uint32_t now, bool newTag, const char *tagUid, bool obstacle) {
  if (routeIdx >= routeLen) { stopMotors(); routeLen = 0; setState(ST_IDLE); return; }
  RouteCmd &c = route[routeIdx];
  switch (c.type) {
    case C_STOP:
      stopMotors(); routeLen = 0; routeIdx = 0; setState(ST_IDLE);   // delivered
      break;

    case C_LEFT: case C_RIGHT: case C_AROUND: {
      int a = (c.type == C_RIGHT) ? 90 : (c.type == C_LEFT) ? -90 : 180;
      int newHeading = (headingDeg + a + 360) % 360;
      stopMotors(); vTaskDelay(pdMS_TO_TICKS(150));
      // turn to the new line's map heading, which also cancels any angle left over from the last leg
      if (!executeGyroTurn(yawDeg + wrap180((float)newHeading - yawDeg))) {
        if (!g_estopReq) failRoute(gyroOk ? "TURN_FAIL" : "GYRO_FAIL");
        return;
      }
      headingDeg = newHeading;
      routeIdx++; resetLineFollow();
      break;
    }

    case C_FORWARD:
      if (legStartMs == 0) { legStartMs = now; resetLineFollow(); driftSum = 0; driftN = 0; }
      // Along a straight line the robot's average heading IS the line's heading, so the average
      // difference between yawDeg and headingDeg is gyro drift. Collected after the first 0.6 s.
      if (gyroOk && elapsed(now, legStartMs, 600)) { driftSum += wrap180(yawDeg - (float)headingDeg); driftN++; }
      if (obstacle) { triggerEstop("OBSTACLE", AUTO_RESUME_AFTER_OBSTACLE); return; }
      if (newTag && strcmp(tagUid, curUid) != 0) {          // arrived at the next node
        if (NODE_CREEP_MS > 0) { setMotorSpeeds(CREEP_PWM, CREEP_PWM); vTaskDelay(pdMS_TO_TICKS(NODE_CREEP_MS)); }
        stopMotors();
        g_legMs = now - legStartMs; g_arrivals++; legStartMs = 0;   // leg time = rough distance (no encoders)
        bool ok = (c.uid[0] == 0) || strcmp(c.uid, tagUid) == 0;
        strlcpy(curUid, tagUid, sizeof(curUid));
        if (driftN >= 100) yawDeg -= DRIFT_GAIN * driftSum / driftN;   // trim gyro drift (>= 1 s of data)
        if (!ok) { failRoute("WRONG_NODE"); return; }
        routeIdx++; resetLineFollow();
        setState(ST_NODE_ARRIVED);
      } else if (!lineFollowStep(now)) {
        failRoute("LINE_LOST");
      }
      break;
  }
}

static void processQueue() {
  static CtlMsg m;
  while (xQueueReceive(g_queue, &m, 0) == pdTRUE) {
    switch (m.type) {
      case M_ESTOP: g_estopReq = true; break;
      case M_RESET:
        motorsEnable(true); routeLen = 0; routeIdx = 0; errCode[0] = 0; resumeAfterObstacle = false;
        legStartMs = 0; g_manualOn = false; resetLineFollow(); setState(ST_IDLE);
        break;
      case M_CANCEL:
        if (state == ST_NAVIGATING || state == ST_NODE_ARRIVED || (state == ST_ESTOP && resumeAfterObstacle)) {
          stopMotors(); motorsEnable(true); routeLen = 0; routeIdx = 0; legStartMs = 0;
          resumeAfterObstacle = false; errCode[0] = 0; setState(ST_IDLE);
        }
        break;
      case M_ROUTE:
        if (state != ST_IDLE && state != ST_NODE_ARRIVED) { strlcpy(errCode, "BUSY", sizeof(errCode)); break; }
        if (g_batV > VBAT_PRESENT && g_batV < VBAT_CRIT) { strlcpy(errCode, "BATT_CRIT", sizeof(errCode)); break; }
        if (m.routeLen == 0 || m.routeLen > MAX_ROUTE) break;
        memcpy(route, m.route, sizeof(RouteCmd) * m.routeLen);
        routeLen = m.routeLen; routeIdx = 0; errCode[0] = 0; resetLineFollow(); legStartMs = 0;
        setState(ST_NAVIGATING);
        break;
      case M_SENSORTEST:
        if (state == ST_IDLE) {
          uint8_t fail = testLineSensors();
          if (fail == 0xFF) break;                          // stopped by an e-stop
          g_sensTested = true; g_sensFail = fail;
          if (fail) strlcpy(errCode, "SENSOR_FAIL", sizeof(errCode));
          else errCode[0] = 0;
        }
        break;
      case M_GYROCAL:
        if (state == ST_IDLE && gyroOk) { if (!calibrateGyroBias()) strlcpy(errCode, "GYRO_FAIL", sizeof(errCode)); }
        break;
      case M_TUNE:                            // values were range-checked on Core 0
        g_kh = m.kh; g_edgeStep = m.es; g_edgeRate = m.er; g_base = constrain(m.speed, 30, MAX_PWM);
        prefs.putFloat("kh", g_kh); prefs.putFloat("es", g_edgeStep); prefs.putFloat("er", g_edgeRate); prefs.putInt("base", g_base);
        break;
      case M_MANUAL:
        if (m.flag) {
          if (state == ST_ESTOP) break;
          stopMotors(); routeLen = 0; routeIdx = 0; legStartMs = 0; g_manL = g_manR = 0;
          g_lastJoyMs = millis(); g_manualOn = true; setState(ST_MANUAL);
        } else {
          g_manualOn = false;
        }
        break;
      case M_HEADING:                         // ignored mid-route; the robot tracks heading itself there
        if (state != ST_NAVIGATING && state != ST_NODE_ARRIVED) {
          headingDeg = ((m.value % 360) + 360) % 360;
          yawDeg = headingDeg;                // you've told it which way it faces: re-anchor the gyro
        }
        break;
    }
  }
}

static void updateTelemetry() {
  Telemetry t;
  t.state = state;
  strlcpy(t.uid, curUid, sizeof(t.uid));
  strlcpy(t.err, errCode, sizeof(t.err));
  t.bat = g_batV; t.dist = g_dist; t.yaw = fmodf(fmodf(yawDeg, 360.0f) + 360.0f, 360.0f); t.heading = headingDeg;
  t.step = routeIdx; t.steps = routeLen; t.edge = edgeTarget;
  t.lineBits = g_lineBits; t.sensFail = g_sensFail;
  t.sensTested = g_sensTested; t.lowBat = (g_batV > VBAT_PRESENT && g_batV < VBAT_LOW);
  t.rfidOk = g_rfidOk; t.gyroOk = gyroOk;
  t.arr = g_arrivals; t.legMs = g_legMs;
  portENTER_CRITICAL(&g_telMux); g_tel = t; portEXIT_CRITICAL(&g_telMux);
}

// ============================================================================
//  CORE 1 : TASKS
// ============================================================================
// One 10 ms step of the robot's behaviour: heading, safety checks and the state machine.
// (Kept separate from the task loop so it can be run in a simulation.)
static void controlTick(uint32_t now, bool newTag, const char *tagUid, bool obstacle) {
  if (gyroOk) readGyroYaw();                // heading kept running in every state (manual driving too)
  if (state != ST_NAVIGATING) readLineSensors();   // keep the dashboard's sensor boxes live
  if (newTag && state != ST_NAVIGATING) strlcpy(curUid, tagUid, sizeof(curUid));   // keep location up to date

  // --- global safety ---
  if (g_estopReq) { g_estopReq = false; if (state != ST_ESTOP || resumeAfterObstacle) triggerEstop("USER", false); }
  if (g_batV > VBAT_PRESENT && g_batV < VBAT_CRIT && state != ST_ESTOP) triggerEstop("BATT_CRIT", false);
  if (STOP_ON_LINK_LOSS_AUTO && g_linkLost && state == ST_NAVIGATING) triggerEstop("LINK_LOST", false);

  // --- FSM ---
  switch (state) {
    case ST_IDLE:
      stopMotors();
      break;

    case ST_NAVIGATING:
      navigateStep(now, newTag, tagUid, obstacle);
      break;

    case ST_NODE_ARRIVED:
      stopMotors();
      if (elapsed(now, stateSince, NODE_DWELL_MS)) setState(routeIdx < routeLen ? ST_NAVIGATING : ST_IDLE);
      break;

    case ST_MANUAL: {
      if (!g_manualOn) { stopMotors(); setState(ST_IDLE); break; }
      // A lost link leaves manual mode, so a reconnected dashboard doesn't find the robot stuck in it.
      if (g_linkLost) { stopMotors(); g_manualOn = false; setState(ST_IDLE); break; }
      if (elapsed(now, g_lastJoyMs, MANUAL_TIMEOUT_MS)) { stopMotors(); break; }   // joystick watchdog
      int l = g_manL, r = g_manR;
      int fwd = (l + r) / 2;
      if (obstacle && fwd > 0) { l -= fwd; r -= fwd; }          // block forward motion only
      setMotorSpeeds(l, r);
      break;
    }

    case ST_ESTOP:
      if (resumeAfterObstacle && routeLen > 0) {                // obstacle gone for 1 s -> carry on
        if (g_dist < 0 || g_dist > RESUME_DIST_CM) {
          if (clearSince == 0) clearSince = now;
          if (now - clearSince > 1000) {
            motorsEnable(true); errCode[0] = 0; resumeAfterObstacle = false; lastEdgeMs = 0; noneSince = 0;
            if (legStartMs) legStartMs += now - pauseStartMs;   // pause doesn't count as leg length
            setState(ST_NAVIGATING);
          }
        } else clearSince = 0;
      }
      break;
  }
}

void taskControlLoop(void *pv) {
  TickType_t last = xTaskGetTickCount();
  g_batV = readBatteryVoltage(); updateMotorScale();
  if (g_batterySense) Serial.printf("Battery: %.2f V (%d%%)\n", g_batV, batteryPercent(g_batV));
  else Serial.println("Battery: not measured (BATTERY_SENSE = false)");
  for (;;) {
    uint32_t now = millis();
    processQueue();

    // --- sensors ---
    if (now - lastBat >= 500) { lastBat = now; g_batV = g_batV * 0.7f + readBatteryVoltage() * 0.3f; updateMotorScale(); }
    if (now - lastUs >= US_PERIOD_MS) {
      lastUs = now; g_dist = readUltrasonicDistance();
      if (g_dist > 0 && g_dist < STOP_DIST_CM) obsCnt++; else obsCnt = 0;
    }
    bool obstacle = obsCnt >= 2;

    char tagUid[21] = ""; bool newTag = false;
    uint32_t seq;
    portENTER_CRITICAL(&g_rfidMux);
    seq = g_rfidSeq;
    if (seq != g_rfidSeqSeen) { strlcpy(tagUid, g_rfidUid, sizeof(tagUid)); newTag = true; }
    portEXIT_CRITICAL(&g_rfidMux);
    g_rfidSeqSeen = seq;

    controlTick(now, newTag, tagUid, obstacle);

    updateTelemetry();

    // After a blocking step (turn, sensor test, flash write) vTaskDelayUntil would return immediately
    // again and again to "catch up", running the loop flat out for up to several hundred iterations:
    // the steering assumes ~10 ms steps and the RFID task never ran. So restart the rhythm instead.
    TickType_t tnow = xTaskGetTickCount();
    if ((TickType_t)(tnow - last) >= pdMS_TO_TICKS(CONTROL_PERIOD_MS)) last = tnow;
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
}

void taskRFID(void *pv) {
  char uid[21];
  uint32_t lastCheck = millis();
  for (;;) {
    if (readRFIDTag(uid)) {
      portENTER_CRITICAL(&g_rfidMux);
      strlcpy(g_rfidUid, uid, sizeof(g_rfidUid));
      g_rfidSeq = g_rfidSeq + 1;
      portEXIT_CRITICAL(&g_rfidMux);
    }
    // A reset or wedged reader is detected and re-initialised.
    if (millis() - lastCheck >= RFID_CHECK_MS) {
      lastCheck = millis();
      if (!rfidHealthy()) { rfidConfigure(); g_rfidOk = rfidHealthy(); }
      else g_rfidOk = true;
    }
    vTaskDelay(pdMS_TO_TICKS(RFID_POLL_MS));
  }
}

// ============================================================================
//  CORE 0 : STORAGE / MAP
// ============================================================================
bool initLittleFS() {
  if (!LittleFS.begin(false)) {
    Serial.println("LittleFS mount failed - run: pio run -t uploadfs");
    return false;
  }
  return true;
}

bool loadMapConfig(const char *filePath) {
  File f = LittleFS.open(filePath, "r");
  if (!f) { Serial.printf("Map file %s missing\n", filePath); return false; }
  JsonDocument doc;
  DeserializationError e = deserializeJson(doc, f);
  f.close();
  if (e) { Serial.printf("Map JSON error: %s\n", e.c_str()); return false; }
  static MapNode tmp[MAX_NODES]; int cnt = 0;   // build aside, then swap in under the lock
  for (JsonObject n : doc["nodes"].as<JsonArray>()) {
    if (cnt >= MAX_NODES) break;
    strlcpy(tmp[cnt].id, n["id"] | "?", sizeof(tmp[0].id));
    strlcpy(tmp[cnt].uid, n["uid"] | "", sizeof(tmp[0].uid));
    for (char *q = tmp[cnt].uid; *q; ++q) *q = toupper((unsigned char)*q);
    cnt++;
  }
  portENTER_CRITICAL(&g_mapMux);
  memcpy(g_nodes, tmp, sizeof(MapNode) * cnt);
  g_nodeCount = cnt;
  portEXIT_CRITICAL(&g_mapMux);
  Serial.printf("Map loaded: %d nodes\n", cnt);
  return true;
}

// Copies the node id out under the lock (a teach-mode save may be rewriting the table).
static void nodeIdForUid(const char *uid, char *out, size_t outSize) {
  if (!uid[0]) { out[0] = 0; return; }
  strlcpy(out, "?", outSize);
  portENTER_CRITICAL(&g_mapMux);
  for (int i = 0; i < g_nodeCount; i++)
    if (strcmp(g_nodes[i].uid, uid) == 0) { strlcpy(out, g_nodes[i].id, outSize); break; }
  portEXIT_CRITICAL(&g_mapMux);
}

// Basic sanity check so a bad upload can't replace a working map.
static bool validMap(JsonDocument &doc) {
  JsonArray nodes = doc["nodes"].as<JsonArray>(), edges = doc["edges"].as<JsonArray>();
  if (nodes.isNull() || edges.isNull() || nodes.size() == 0 || nodes.size() > MAX_NODES) return false;
  for (JsonObject n : nodes) if (!n["id"].is<const char *>()) return false;
  for (JsonObject e : edges) {
    if (!e["from"].is<const char *>() || !e["to"].is<const char *>()) return false;
    if (!e["dir"].is<int>() && !e["dir"].is<float>()) return false;
    const char *from = e["from"].as<const char *>(), *to = e["to"].as<const char *>();
    bool f = false, t = false;
    for (JsonObject n : nodes) {
      const char *id = n["id"].as<const char *>();
      if (!strcmp(id, from)) f = true;
      if (!strcmp(id, to)) t = true;
    }
    if (!f || !t) return false;
  }
  return true;
}

// ============================================================================
//  CORE 0 : WEB / WEBSOCKET
// ============================================================================
static void sendCtl(const CtlMsg &m) { xQueueSend(g_queue, &m, 0); }
static void sendSimple(MsgType t) { static CtlMsg m; memset(&m, 0, sizeof(m)); m.type = t; sendCtl(m); }

void processManualCommand(float xAxis, float yAxis) {
  if (!isfinite(xAxis) || !isfinite(yAxis)) xAxis = yAxis = 0;
  xAxis = constrain(xAxis, -1.0f, 1.0f);
  yAxis = constrain(yAxis, -1.0f, 1.0f);
  float l = yAxis + xAxis, r = yAxis - xAxis;           // x>0 = steer right
  float m = max(1.0f, max(fabsf(l), fabsf(r)));
  g_manL = (int)(l / m * MANUAL_MAX_PWM);
  g_manR = (int)(r / m * MANUAL_MAX_PWM);
  g_lastJoyMs = millis();
}

static CmdType cmdFromString(const char *s, bool &ok) {
  ok = true;
  if (!strcmp(s, "FORWARD")) return C_FORWARD;
  if (!strcmp(s, "TURN_LEFT")) return C_LEFT;
  if (!strcmp(s, "TURN_RIGHT")) return C_RIGHT;
  if (!strcmp(s, "TURN_AROUND")) return C_AROUND;
  if (!strcmp(s, "STOP")) return C_STOP;
  ok = false; return C_STOP;
}

static bool inRange(float v, float lo, float hi) { return isfinite(v) && v >= lo && v <= hi; }

void parseWebSocketMessage(uint8_t *payload, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) return;
  const char *t = doc["t"] | "";

  if (!strcmp(t, "ping")) { g_lastHeartbeat = millis(); return; }
  if (!strcmp(t, "joy"))  { g_lastHeartbeat = millis(); processManualCommand(doc["x"] | 0.0f, doc["y"] | 0.0f); return; }
  if (!strcmp(t, "estop")) { g_estopReq = true; sendSimple(M_ESTOP); return; }   // flag acts instantly
  if (!strcmp(t, "reset"))  { sendSimple(M_RESET); return; }
  if (!strcmp(t, "cancel")) { sendSimple(M_CANCEL); return; }
  if (!strcmp(t, "sensortest")) { sendSimple(M_SENSORTEST); return; }
  if (!strcmp(t, "gyrocal"))   { sendSimple(M_GYROCAL); return; }
  if (!strcmp(t, "manual")) { static CtlMsg m; memset(&m, 0, sizeof(m)); m.type = M_MANUAL; m.flag = doc["on"] | false; sendCtl(m); return; }
  if (!strcmp(t, "heading")) { static CtlMsg m; memset(&m, 0, sizeof(m)); m.type = M_HEADING; m.value = doc["v"] | 0; sendCtl(m); return; }
  if (!strcmp(t, "tune")) {
    static CtlMsg m; memset(&m, 0, sizeof(m)); m.type = M_TUNE;
    m.kh = doc["kh"] | (float)g_kh; m.es = doc["es"] | (float)g_edgeStep; m.er = doc["er"] | (float)g_edgeRate; m.speed = doc["speed"] | (int)g_base;
    // reject nonsense (NaN, negative, absurd) instead of saving it to flash
    if (!inRange(m.kh, 0, 20) || !inRange(m.es, 0, 15) || !inRange(m.er, 0, 200) || m.speed < 30 || m.speed > MAX_PWM) return;
    sendCtl(m); return;
  }
  if (!strcmp(t, "route")) {
    static CtlMsg m; memset(&m, 0, sizeof(m)); m.type = M_ROUTE;
    for (JsonObject o : doc["cmds"].as<JsonArray>()) {
      if (m.routeLen >= MAX_ROUTE) return;                                   // too long: reject
      bool ok; RouteCmd &rc = m.route[m.routeLen];
      rc.type = cmdFromString(o["c"] | "", ok);
      if (!ok) return;
      strlcpy(rc.uid, o["uid"] | "", sizeof(rc.uid));
      for (char *p = rc.uid; *p; ++p) *p = toupper((unsigned char)*p);
      m.routeLen++;
    }
    if (m.routeLen > 0) sendCtl(m);
  }
}

void onWebSocketEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  static char rx[WS_RX_MAX];
  static uint32_t rxClient = 0;
  switch (type) {
    case WS_EVT_CONNECT: {
      g_lastHeartbeat = millis();
      JsonDocument d; d["t"] = "cfg"; d["kh"] = (float)g_kh; d["es"] = (float)g_edgeStep; d["er"] = (float)g_edgeRate; d["speed"] = (int)g_base;
      String s; serializeJson(d, s); client->text(s);
      break;
    }
    case WS_EVT_DISCONNECT: break;
    case WS_EVT_DATA: {
      AwsFrameInfo *info = (AwsFrameInfo *)arg;
      if (!info->final || info->opcode != WS_TEXT) break;          // browsers send one unfragmented text frame
      if (info->index == 0 && info->len == len) { parseWebSocketMessage(data, len); break; }
      // A long route (or a slow link) can split one frame across TCP packets: reassemble it.
      if (info->len >= WS_RX_MAX || info->index + len > info->len) break;
      if (info->index == 0) rxClient = client->id();
      else if (client->id() != rxClient) break;
      memcpy(rx + info->index, data, len);
      if (info->index + len == info->len) parseWebSocketMessage((uint8_t *)rx, info->len);
      break;
    }
    default: break;
  }
}

void initWebSocket() {
  ws.onEvent(onWebSocketEvent);
  server.addHandler(&ws);
}

void initWebServer() {
  server.on("/api/map", HTTP_GET, [](AsyncWebServerRequest *r) {
    AsyncWebServerResponse *res = r->beginResponse(LittleFS, "/map.json", "application/json");
    res->addHeader("Cache-Control", "no-store");                    // never show a stale map after a save
    r->send(res);
  });
  // Save a map built by the dashboard's teach mode. The body is collected into a per-request buffer
  // and the reply is sent from the request handler (called after the whole body has arrived). The
  // new map is validated and written to a temporary file first, so a bad upload can't destroy the
  // working map.
  server.on("/api/map", HTTP_POST,
    [](AsyncWebServerRequest *r) {
      char *buf = (char *)r->_tempObject;
      size_t n = r->contentLength();
      if (!buf) { r->send(n > MAP_MAX_BYTES ? 413 : 400, "text/plain", n > MAP_MAX_BYTES ? "Map too large" : "No map received"); return; }
      buf[n] = 0;
      JsonDocument doc;
      bool ok = !deserializeJson(doc, buf, n) && validMap(doc);
      if (ok) {
        File f = LittleFS.open("/map.tmp", "w");
        ok = f && f.write((const uint8_t *)buf, n) == n;
        if (f) f.close();
        if (ok) { LittleFS.remove("/map.json"); ok = LittleFS.rename("/map.tmp", "/map.json"); }
      }
      if (ok) ok = loadMapConfig("/map.json");
      r->send(ok ? 200 : 400, "text/plain", ok ? "saved" : "invalid map");
    },
    nullptr,
    [](AsyncWebServerRequest *r, uint8_t *data, size_t len, size_t index, size_t total) {
      if (index == 0 && total > 0 && total <= MAP_MAX_BYTES && !r->_tempObject) r->_tempObject = malloc(total + 1);
      char *buf = (char *)r->_tempObject;
      if (buf && index + len <= total) memcpy(buf + index, data, len);
    });
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.onNotFound([](AsyncWebServerRequest *r) { r->send(404, "text/plain", "Not found"); });
  server.begin();
}

void checkWatchdogTimeout() {
  uint32_t hb = g_lastHeartbeat;             // read before millis() so now >= hb
  g_linkLost = (ws.count() == 0) || elapsed(millis(), hb, HB_TIMEOUT_MS);
}

void broadcastTelemetry() {
  Telemetry t;
  portENTER_CRITICAL(&g_telMux); t = g_tel; portEXIT_CRITICAL(&g_telMux);
  char node[12]; nodeIdForUid(t.uid, node, sizeof(node));
  JsonDocument d;
  d["t"] = "tel";
  d["s"] = STATE_NAMES[t.state];
  d["uid"] = t.uid;
  d["node"] = node;
  d["err"] = t.err;
  d["bat"] = roundf(t.bat * 100) / 100;
  d["pct"] = batteryPercent(t.bat);                             // -1 = no battery reading
  d["d"] = roundf(t.dist * 10) / 10;
  d["yaw"] = roundf(t.yaw * 10) / 10;
  d["hd"] = t.heading;
  d["i"] = t.step; d["n"] = t.steps; d["edge"] = roundf(t.edge * 10) / 10;
  d["arr"] = t.arr; d["leg"] = t.legMs;
  d["st"] = t.sensTested; d["sf"] = t.sensFail; d["lb"] = t.lowBat; d["rf"] = t.rfidOk; d["gy"] = t.gyroOk;
  JsonArray ir = d["ir"].to<JsonArray>();                       // [left, right], 1 = over the line
  ir.add(t.lineBits & 1); ir.add((t.lineBits >> 1) & 1);
  char buf[512];
  size_t n = serializeJson(d, buf, sizeof(buf));
  if (n > 0 && n < sizeof(buf)) ws.textAll(buf, n);
}

void taskNetworkLoop(void *pv) {
  uint32_t lastTel = 0, lastClean = 0;
  for (;;) {
    uint32_t now = millis();
    checkWatchdogTimeout();
    if (now - lastClean > 1000) { lastClean = now; ws.cleanupClients(); }
    if (now - lastTel >= 150) { lastTel = now; if (ws.count() > 0) broadcastTelemetry(); }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ============================================================================
//  ARDUINO ENTRY
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nADR-1 booting (keep the robot still for gyro calibration)");

  g_queue = xQueueCreate(4, sizeof(CtlMsg));   // before the web server can receive anything
  initMotors();                 // brakes + enables driver
  emergencyStop();              // stay disabled until everything is up
  initSensors();
  loadPrefs();
  applySensorGeometry(SENSOR_AHEAD_CM, SENSOR_GAP_CM, TAPE_WIDTH_CM);
  Serial.printf("Steer gain %.2f, step %.1f deg, swing %.0f deg/s, speed %d\n", (float)g_kh, (float)g_edgeStep, (float)g_edgeRate, (int)g_base);

  if (initLittleFS()) loadMapConfig("/map.json");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("Dashboard: http://%s/\n", WiFi.softAPIP().toString().c_str());
  initWebSocket();
  initWebServer();
  motorsEnable(true);
  stateSince = millis();

  xTaskCreatePinnedToCore(taskControlLoop, "control", 6144, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(taskRFID, "rfid", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(taskNetworkLoop, "network", 6144, nullptr, 1, nullptr, 0);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }

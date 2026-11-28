// ============================================================================
//  LFR_Competition.ino  —  competition firmware for the nCrypt 2026 line follower
//
//  Hardware : ESP32 (D0WD) + TB6612FNG + 2x N20 6 V 600 RPM (no encoders)
//             SmartElex RLS-08 8-channel IR array (15 mm pitch, ~15 cm ahead
//             of the wheel axle, powered from 5 V) + 2S LiPo.
//  Wiring, motor directions and your verified 100/106 straight-line trim are
//  UNCHANGED from your working code.
//
//  How to use (no laptop needed at the track):
//    * Power on with the sensor bar over WHITE (GPIO12 is a boot strapping pin).
//    * Hold BOOT >= 1 s, release, then slide the robot left/right across the
//      line for 5 s.            -> calibration (saved in flash, survives power off)
//      1 wiggle = calibration OK, 3 wiggles = failed (old calibration kept).
//    * Put the robot on the line, tap BOOT, take your hand away -> runs 0.8 s later.
//    * Tap BOOT at any time while running -> stops.
//    * Serial Monitor 115200, line ending "Newline": type  help  for tuning
//      commands (only while stopped).  "dump" prints a log of the last run.
//
//  See README.md for the full test procedure and tuning guide.
//  To go back to your old code, upload LFR_Original/LFR_Original.ino.
// ============================================================================

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// =====================================
// WIRING (unchanged from your robot)
// =====================================

#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 18
#define BIN2 19

#define STBY 23

#define BUTTON_PIN 0   // on-board BOOT button, active LOW, only read after boot

// LEFT TO RIGHT: A8 A7 A6 A5 A4 A3 A2 A1
static const uint8_t SENSOR_PIN[8] = {22, 33, 32, 34, 35, 12, 2, 15};
static const uint8_t NUM_SENSORS = 8;
static const uint8_t DIGITAL_CH = 0;     // A8 on GPIO22 has no ADC -> digital only

// Both motors needed reversing on your robot
static const bool LEFT_REVERSED = true;
static const bool RIGHT_REVERSED = true;

// =====================================
// FIXED LIMITS (not tunable at run time)
// =====================================

static const uint32_t LOOP_US = 1000;        // control loop: 1 kHz, fixed rate
static const int PWM_LIMIT = 200;            // hard cap per wheel. 6 V motors on 2S: 200/255 x 8.4 V = 6.6 V
static const int NOISE_FLOOR = 60;           // normalised readings below this are treated as white
static const int SEEN_LEVEL = 250;           // strongest sensor must reach this for "line seen"
static const int BLACK_LEVEL = 500;          // per-sensor black/white decision for pattern detection
static const int MIN_CAL_RANGE = 300;        // ADC counts white->black for a channel to be usable
static const uint8_t LOST_CONFIRM = 3;       // empty frames in a row before reacting to line loss
static const uint8_t FOUND_CONFIRM = 2;      // frames in a row to accept a re-found line
static const int EDGE_ERR = 1800;            // |error| at loss above which the line left by a side
static const int LATCH_OVERRIDE_ERR = 2200;  // line left clearly by the other side: beats the memory
static const uint32_t LATCH_MS = 450;        // a seen corner/branch/fork stays relevant this long
static const int STRAIGHT_ERR = 600;         // |error| below this counts as "on a straight"
static const float D_ALPHA = 0.25f;          // derivative low-pass, per 1 ms tick
static const uint32_t CAL_MS = 5000;         // manual calibration sweep duration
static const uint32_t LONG_PRESS_MS = 1000;  // hold BOOT this long to calibrate
static const uint32_t START_DELAY_MS = 800;  // after releasing BOOT, before the robot moves
static const uint32_t RUN_GRACE_MS = 1500;   // no all-black stop right after start (start box)
static const float RECOVERY_LIMIT_MS = 2500; // max total brake/turn/gap/search time without solid following
static const uint32_t SOLID_FOLLOW_MS = 300; // following this long resets the recovery budget
static const uint32_t HALT_BRAKE_MS = 300;   // short-brake time when stopping, then motors off
static const int SIGNAL_PWM = 75;            // wiggle used as a "beep" (no LED available)

// =====================================
// TUNABLE SETTINGS
// change with:  set <name> <value>   then  save
// =====================================

struct Settings {
  uint32_t magic;
  uint32_t defaultsHash;   // saved values are ignored if you change code defaults
  float kp;                // PWM per error unit (1000 units = one sensor pitch = 15 mm)
  float kd;                // PWM per (error unit per ms)
  float rightScale;        // right PWM = left PWM x this. 1.06 = your verified 100/106
  float slowGain;          // fraction of speed removed when the line is at the array edge
  int32_t baseCruise;      // normal base speed (PWM, left-wheel units)
  int32_t baseBoost;       // base speed after the line has been centred for boostDelayMs
  int32_t baseMin;         // never slow below this while following
  int32_t baseCorner;      // speed while a corner/crossing/fork is near
  int32_t accel;           // base speed ramp-up, PWM per 10 ms (slow-down is instant)
  int32_t boostDelayMs;
  int32_t maxReverse;      // inner wheel may reverse to -maxReverse while following
  int32_t turnPwm;         // pivot speed for corners and search (outer +, inner -)
  int32_t turnExitErr;     // pivot ends once the line is within this of centre
  int32_t unwindMs;        // counter-rotation pulse after a pivot, kills the spin
  int32_t brakeMs;         // short-brake before a pivot (scaled by speed)
  int32_t turnTimeoutMs;   // pivot this long without finding the line -> stop
  int32_t gapMs;           // line vanished while centred: drive straight this long
  int32_t gapPwm;
  int32_t searchMs;        // search sweep: dir x1, other dir x2, back x1
  int32_t allBlackStopMs;  // all sensors black this long -> stop (finish box / lifted)
  int32_t junctionTurn;    // at a T where the line ends: 0 = go straight then search, -1 left, +1 right
  int32_t runTimeoutS;     // safety stop (rules: 3 minutes per run)
};

static Settings S;

struct Param {
  const char *name;
  bool isFloat;
  void *ptr;
  float lo, hi;
  const char *help;
};

static const Param PARAMS[] = {
  {"kp",             true,  &S.kp,             0.0f,  0.5f,  "steering P"},
  {"kd",             true,  &S.kd,             0.0f,  5.0f,  "steering D"},
  {"rightScale",     true,  &S.rightScale,     0.8f,  1.3f,  "right motor trim (1.06 = 100/106)"},
  {"slowGain",       true,  &S.slowGain,       0.0f,  0.9f,  "slow-down in curves"},
  {"baseCruise",     false, &S.baseCruise,     40,    PWM_LIMIT, "normal speed"},
  {"baseBoost",      false, &S.baseBoost,      40,    PWM_LIMIT, "straight speed"},
  {"baseMin",        false, &S.baseMin,        30,    PWM_LIMIT, "minimum following speed"},
  {"baseCorner",     false, &S.baseCorner,     30,    PWM_LIMIT, "speed near corners/crossings"},
  {"accel",          false, &S.accel,          1,     50,    "speed ramp, PWM per 10 ms"},
  {"boostDelayMs",   false, &S.boostDelayMs,   0,     2000,  "centred time before boost"},
  {"maxReverse",     false, &S.maxReverse,     0,     150,   "inner wheel reverse limit"},
  {"turnPwm",        false, &S.turnPwm,        40,    PWM_LIMIT, "pivot speed"},
  {"turnExitErr",    false, &S.turnExitErr,    300,   3400,  "pivot exit window"},
  {"unwindMs",       false, &S.unwindMs,       0,     120,   "counter-rotation after pivot"},
  {"brakeMs",        false, &S.brakeMs,        0,     150,   "brake before pivot"},
  {"turnTimeoutMs",  false, &S.turnTimeoutMs,  200,   3000,  "pivot give-up time"},
  {"gapMs",          false, &S.gapMs,          0,     1500,  "straight drive over gaps"},
  {"gapPwm",         false, &S.gapPwm,         40,    PWM_LIMIT, "gap speed"},
  {"searchMs",       false, &S.searchMs,       0,     1500,  "search sweep time"},
  {"allBlackStopMs", false, &S.allBlackStopMs, 50,    5000,  "all-black stop time"},
  {"junctionTurn",   false, &S.junctionTurn,   -1,    1,     "T-junction: 0 straight, -1 L, 1 R"},
  {"runTimeoutS",    false, &S.runTimeoutS,    5,     600,   "run time limit"},
};
static const uint8_t NUM_PARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

// =====================================
// CALIBRATION DATA (saved in flash)
// =====================================

struct Calib {
  uint32_t magic;
  uint16_t lo[8];          // white level (ADC counts)
  uint16_t hi[8];          // black level (ADC counts)
  uint8_t valid[8];
  uint8_t digitalBlack;    // level GPIO22 reads over black
  uint8_t ok;
};

static Calib cal;
static bool useCh[8];   // usable channel: calibrated OK, or a broken interior one estimated from neighbours
static int32_t centerPos = 3500;   // where the line is steered to; moves onto a neighbour if A5/A4 is dead

static const uint32_t SETTINGS_MAGIC = 0x4C465331;  // "LFS1"
static const uint32_t CALIB_MAGIC = 0x4C464331;     // "LFC1"

// =====================================
// RUN-TIME TYPES
// =====================================

enum State : uint8_t {
  ST_IDLE, ST_ARMED, ST_CAL, ST_FOLLOW, ST_BRAKE, ST_TURN, ST_GAP, ST_SEARCH, ST_HALT, ST_UNWIND
};
static const char *const STATE_NAME[] = {
  "IDLE", "ARMED", "CAL", "FOLLOW", "BRAKE", "TURN", "GAP", "SEARCH", "HALT", "UNWIND"
};

struct Frame {
  int16_t raw[8];     // ADC counts (A8: 0/1)
  int16_t v[8];       // normalised 0 (white) .. 1000 (black)
  uint8_t mask;       // bit i = sensor i reads black
  bool seen;          // line visible somewhere
  int16_t pos;        // 0 (under A8, far left) .. 7000 (under A1, far right)
  int8_t branch;      // wide black run touching one edge: -1 left, +1 right (corner / side branch)
  bool cross;         // (nearly) every sensor black: crossing, T, finish box or lifted robot
  int8_t split;       // a second, separate black cluster on this side (fork / acute angle)
};

struct LogRec {       // flight recorder entry, 16 bytes
  uint32_t t;
  int16_t pos, err, base, left, right;
  uint8_t state, mask;
};

static const uint16_t LOG_N = 2500;   // 10 s at one entry per 4 ms
static LogRec logBuf[LOG_N];
static uint16_t logHead = 0;
static uint16_t logCount = 0;

struct RunStats {
  uint32_t startMs, durationMs, maxTickUs;
  uint16_t turnsL, turnsR, brakes, gaps, searches;
  const char *reason;
};

static RunStats stats;

// =====================================
// RUN-TIME STATE
// =====================================

static Preferences prefs;
static State state = ST_IDLE;
static uint32_t stateMs = 0;          // when the current state (or search phase) began
static uint32_t nextTickUs = 0, lastTickUs = 0;
static uint32_t tickCount = 0;

static float base = 0;                // current base speed (PWM)
static float dFilt = 0;               // filtered derivative of the error
static int32_t prevErr = 0, heldErr = 0, lastSeenErr = 0;
static int32_t trackPos = 3500;       // where we believe the line is (keeps tracking sticky)
static uint8_t lostTicks = 0, foundTicks = 0, splitTicks = 0;
static float straightMs = 0;
static float crossMs = 0;
static int8_t latchSide = 0;
static uint32_t latchMs = 0;
static int8_t turnSide = -1, searchDir = -1;
static float turnScale = 1.0f;        // pivot speed factor; drops each time a pivot overshoots
static uint8_t searchPhase = 0;
static uint32_t brakeDurMs = 0;
static float gapSpeed = 0;
static uint32_t followSinceMs = 0;
static float recoveryMs = 0;          // recovery time since the last solid stretch of following
static uint32_t armUntilMs = 0;
static uint32_t idleSinceHaltMs = 0;  // presses right after a stop are ignored...
static bool haltLockout = false;      // ...but only after a run has actually stopped
static int16_t lastLeftCmd = 0, lastRightCmd = 0;
static int8_t motorDir[2] = {99, 99};

// calibration in progress
static uint16_t calLo[8], calHi[8];
static uint16_t calHist[8][64];       // per-channel histogram (64-count bins) to find the real white level
static uint32_t calHigh = 0, calSamples = 0;

// button
static bool btnRaw = false, btnStable = false, btnLongFired = false;
static bool btnSwallow = false;       // this press already stopped the robot: ignore its release
static uint32_t btnEdgeMs = 0, btnDownMs = 0;

// serial command line
static char cmdBuf[64];
static uint8_t cmdLen = 0;

enum BtnEvent : uint8_t { BTN_NONE, BTN_DOWN, BTN_SHORT, BTN_LONG_HELD, BTN_LONG_RELEASED };

// =====================================
// PROTOTYPES
// =====================================

static void setMotor(uint8_t m, int pwm);
static void drive(float left, float right);
static void pivot(int8_t side, int pwm);
static void brakeMotors();
static void motorsOff();
static void signalPulses(uint8_t n);
static void readSensors(Frame &f);
static void analyse(Frame &f);
static void startCalibration(uint32_t nowMs);
static void tickCalibration(uint32_t nowMs);
static void finishCalibration();
static void arm(uint32_t nowMs);
static void startRun(const Frame &f, uint32_t nowMs);
static void halt(const char *reason, uint32_t nowMs);
static void setState(State s, uint32_t nowMs);
static void resumeFollow(const Frame &f, uint32_t nowMs);
static void onLineLost(uint32_t nowMs);
static void enterTurn(int8_t side, uint32_t nowMs);
static void enterSearch(int8_t dir, uint32_t nowMs);
static void tickFollow(const Frame &f, uint32_t nowMs, float dtMs);
static void tickBrake(const Frame &f, uint32_t nowMs);
static void tickTurn(const Frame &f, uint32_t nowMs);
static void tickUnwind(const Frame &f, uint32_t nowMs);
static void tickGap(const Frame &f, uint32_t nowMs);
static void updateUsable();
static void tickSearch(const Frame &f, uint32_t nowMs);
static bool inRecovery();
static bool isRunning();
static BtnEvent pollButton(uint32_t nowMs);
static void record(const Frame &f, uint32_t nowMs);
static void pollSerial();
static void handleCommand(char *line);
static void printSettings();
static void printCalib();
static void printStats();
static void dumpLog();
static void liveView(bool rawMode);
static void motorTest();
static void pivotTest(int ms);
static uint32_t defaultsHash();
static void loadSettings();
static void saveSettings();
static void loadCalib();
static void clampSettings();
static void loadDefaults(Settings &s);

// =====================================
// DEFAULT SETTINGS (edit here, or use set/save over serial)
// =====================================

static void loadDefaults(Settings &s) {
  memset(&s, 0, sizeof(s));
  // Gentle defaults that match your original, proven code: same Kp, same D
  // strength (your Kd 0.045 per ~5.3 ms loop = 0.24 per ms), base speed 100,
  // inner wheel never reverses while following. Speed up with "set" later.
  s.kp = 0.022f;
  s.kd = 0.24f;
  s.rightScale = 1.06f;
  s.slowGain = 0.45f;
  s.baseCruise = 100;
  s.baseBoost = 115;
  s.baseMin = 70;
  s.baseCorner = 85;
  s.accel = 3;
  s.boostDelayMs = 200;
  s.maxReverse = 0;
  s.turnPwm = 80;
  s.turnExitErr = 2000;
  s.unwindMs = 25;
  s.brakeMs = 30;
  s.turnTimeoutMs = 900;
  s.gapMs = 250;
  s.gapPwm = 90;
  s.searchMs = 300;
  s.allBlackStopMs = 300;
  s.junctionTurn = 0;
  s.runTimeoutS = 180;
}

// =====================================
// SMALL HELPERS
// =====================================

static inline int clampi(int x, int lo, int hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline int32_t absi(int32_t x) { return x < 0 ? -x : x; }
static inline int8_t sgn(int32_t x) { return x < 0 ? -1 : (x > 0 ? 1 : 0); }

// =====================================
// MOTORS
// =====================================

// Same TB6612 logic as your original setMotor(): IN1/IN2 select direction,
// PWM sets duty, IN1 = IN2 = LOW at zero. Direction pins are only rewritten
// when the direction changes.
static void setMotor(uint8_t m, int pwm) {
  bool reversed = (m == 0) ? LEFT_REVERSED : RIGHT_REVERSED;
  uint8_t in1 = (m == 0) ? AIN1 : BIN1;
  uint8_t in2 = (m == 0) ? AIN2 : BIN2;
  uint8_t pwmPin = (m == 0) ? PWMA : PWMB;

  pwm = clampi(pwm, -PWM_LIMIT, PWM_LIMIT);
  if (reversed) pwm = -pwm;

  int8_t dir = pwm > 0 ? 1 : (pwm < 0 ? -1 : 0);
  if (dir != motorDir[m]) {
    if (dir > 0) {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
    } else if (dir < 0) {
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
    } else {
      digitalWrite(in1, LOW);
      digitalWrite(in2, LOW);
    }
    motorDir[m] = dir;
  }
  analogWrite(pwmPin, pwm < 0 ? -pwm : pwm);
}

// left/right in "left-wheel units": the right wheel gets your 100/106 trim
static void drive(float left, float right) {
  int l = (int)lroundf(left);
  int r = (int)lroundf(right * S.rightScale);
  l = clampi(l, -PWM_LIMIT, PWM_LIMIT);
  r = clampi(r, -PWM_LIMIT, PWM_LIMIT);
  lastLeftCmd = (int16_t)l;
  lastRightCmd = (int16_t)r;
  setMotor(0, l);
  setMotor(1, r);
}

// spin in place: side -1 = turn left (left wheel back, right wheel forward)
static void pivot(int8_t side, int pwm) {
  if (side < 0) drive(-pwm, pwm);
  else drive(pwm, -pwm);
}

// TB6612 short brake: IN1 = IN2 = HIGH
static void brakeMotors() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  motorDir[0] = motorDir[1] = 2;   // force a direction rewrite next time
  lastLeftCmd = lastRightCmd = 0;
}

static void motorsOff() {
  setMotor(0, 0);
  setMotor(1, 0);
  digitalWrite(STBY, LOW);
  lastLeftCmd = lastRightCmd = 0;
}

// No free LED (GPIO2 is a sensor), so the wheels "wiggle" as a signal.
static void signalPulses(uint8_t n) {
  digitalWrite(STBY, HIGH);
  for (uint8_t i = 0; i < n; i++) {
    drive(SIGNAL_PWM, SIGNAL_PWM);
    delay(40);
    drive(-SIGNAL_PWM, -SIGNAL_PWM);
    delay(40);
    brakeMotors();
    delay(160);
  }
  motorsOff();
}

// =====================================
// SENSORS
// =====================================

static void readSensors(Frame &f) {
  // ADC1 channels (GPIO33/32/34/35) then ADC2 (GPIO12/2/15). Wi-Fi/BT stay off.
  for (uint8_t i = 1; i < NUM_SENSORS; i++) {
    f.raw[i] = (int16_t)analogRead(SENSOR_PIN[i]);
  }
  f.raw[DIGITAL_CH] = (int16_t)digitalRead(SENSOR_PIN[DIGITAL_CH]);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!cal.valid[i]) {
      f.v[i] = 0;
      continue;
    }
    if (i == DIGITAL_CH) {
      f.v[i] = (f.raw[i] == cal.digitalBlack) ? 1000 : 0;
      continue;
    }
    int32_t span = (int32_t)cal.hi[i] - (int32_t)cal.lo[i];
    int32_t x = ((int32_t)f.raw[i] - (int32_t)cal.lo[i]) * 1000 / span;
    x = clampi(x, 0, 1000);
    if (x < NOISE_FLOOR) x = 0;
    f.v[i] = (int16_t)x;
  }
  // A broken interior channel is estimated from its neighbours: a line
  // centred on it shows up as two partial readings on either side.
  for (uint8_t i = 1; i < NUM_SENSORS - 1; i++) {
    if (cal.valid[i] || !useCh[i]) continue;
    int m = f.v[i - 1] < f.v[i + 1] ? f.v[i - 1] : f.v[i + 1];
    f.v[i] = (int16_t)clampi(m * 4, 0, 1000);
  }
}

static void updateUsable() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    bool interior = i > 0 && i < NUM_SENSORS - 1;
    useCh[i] = cal.valid[i] || (interior && cal.valid[i - 1] && cal.valid[i + 1]);
  }
  // A narrow line centred on a dead middle sensor is invisible to its
  // neighbours, so follow it under the working one instead.
  centerPos = 3500;
  if (!cal.valid[3] && cal.valid[4]) centerPos = 4000;
  else if (!cal.valid[4] && cal.valid[3]) centerPos = 3000;
}

// Turns the 8 readings into: line seen?, line position, and track features.
static void analyse(Frame &f) {
  bool blk[8];
  int vmax = 0, imax = -1;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    blk[i] = useCh[i] && f.v[i] >= BLACK_LEVEL;
    if (useCh[i] && f.v[i] > vmax) {
      vmax = f.v[i];
      imax = i;
    }
  }
  // An unusable channel copies its neighbours so it does not split patterns.
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (useCh[i]) continue;
    if (i == 0) blk[i] = blk[1];
    else if (i == NUM_SENSORS - 1) blk[i] = blk[NUM_SENSORS - 2];
    else blk[i] = blk[i - 1] && blk[i + 1];
  }

  f.mask = 0;
  uint8_t nBlack = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (blk[i]) {
      f.mask |= (uint8_t)(1u << i);
      nBlack++;
    }
  }

  // contiguous black runs
  uint8_t runS[4], runE[4], nRuns = 0;
  for (uint8_t i = 0; i < NUM_SENSORS;) {
    if (!blk[i]) {
      i++;
      continue;
    }
    uint8_t s = i;
    while (i < NUM_SENSORS && blk[i]) i++;
    if (nRuns < 4) {
      runS[nRuns] = s;
      runE[nRuns] = (uint8_t)(i - 1);
    }
    nRuns++;
  }

  f.cross = nBlack >= 7;
  f.branch = 0;
  f.split = 0;
  for (uint8_t r = 0; r < nRuns && r < 4; r++) {
    if (runS[r] <= 1 && runE[r] >= 6) f.cross = true;
  }
  if (!f.cross) {
    for (uint8_t r = 0; r < nRuns && r < 4; r++) {
      if (runE[r] - runS[r] + 1 < 4) continue;   // a normal 15-25 mm line covers at most 2-3
      if (runS[r] <= 1 && runE[r] <= 5) f.branch = -1;
      else if (runE[r] >= 6 && runS[r] >= 2) f.branch = 1;
    }
  }

  f.seen = vmax >= SEEN_LEVEL;
  f.pos = (int16_t)trackPos;
  if (!f.seen) return;

  // Position: centroid of the 3 sensors around the black sensor closest to
  // where the line was last seen. Ignores side branches and second lines.
  int anchor = imax;
  int32_t best = 100000;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!useCh[i] || f.v[i] < BLACK_LEVEL) continue;
    int32_t d = absi((int32_t)i * 1000 - trackPos);
    // on a tie (two lines merging) stay with the one nearer the centre
    bool tieNearer = d == best && absi((int32_t)i * 1000 - 3500) < absi((int32_t)anchor * 1000 - 3500);
    if (d < best || tieNearer) {
      best = d;
      anchor = i;
    }
  }
  int32_t sw = 0, s = 0;
  for (int j = anchor - 1; j <= anchor + 1; j++) {
    if (j < 0 || j >= NUM_SENSORS || !useCh[j]) continue;
    sw += f.v[j];
    s += (int32_t)f.v[j] * j * 1000;
  }
  if (sw > 0) f.pos = (int16_t)(s / sw);
  trackPos = f.pos;

  // Two separate clusters: remember which side the other one is on.
  if (nRuns == 2) {
    int8_t mine = -1;
    for (uint8_t r = 0; r < 2; r++) {
      if (anchor >= runS[r] && anchor <= runE[r]) mine = (int8_t)r;
    }
    if (mine >= 0) {
      uint8_t other = (uint8_t)(1 - mine);
      f.split = (runE[other] < anchor) ? -1 : 1;
    }
  }
}

// =====================================
// CALIBRATION (manual sweep, saved to flash)
// =====================================

static void startCalibration(uint32_t nowMs) {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    calLo[i] = 4095;
    calHi[i] = 0;
  }
  memset(calHist, 0, sizeof(calHist));
  calHigh = 0;
  calSamples = 0;
  Serial.println();
  Serial.println("=== CALIBRATION: slide the robot left/right across the line for 5 s ===");
  signalPulses(1);
  setState(ST_CAL, millis());
  (void)nowMs;
}

static void tickCalibration(uint32_t nowMs) {
  // two reads averaged per channel, so single noise spikes don't set min/max
  for (uint8_t i = 1; i < NUM_SENSORS; i++) {
    uint16_t a = (uint16_t)analogRead(SENSOR_PIN[i]);
    uint16_t b = (uint16_t)analogRead(SENSOR_PIN[i]);
    uint16_t x = (uint16_t)((a + b) / 2);
    if (x < calLo[i]) calLo[i] = x;
    if (x > calHi[i]) calHi[i] = x;
    if (calHist[i][x >> 6] < 65535) calHist[i][x >> 6]++;
  }
  if (digitalRead(SENSOR_PIN[DIGITAL_CH]) == HIGH) calHigh++;
  calSamples++;
  if (nowMs - stateMs >= CAL_MS) finishCalibration();
}

static void finishCalibration() {
  Calib c;
  memset(&c, 0, sizeof(c));
  c.magic = CALIB_MAGIC;
  uint8_t nValid = 0, nMid = 0;

  for (uint8_t i = 1; i < NUM_SENSORS; i++) {
    // White = the typical reading (25th percentile), NOT the lowest one: a
    // single extra-white reading (shiny floor, noise, pressing down) would
    // otherwise make normal white paper look partly black -> phantom line.
    uint32_t need = calSamples / 4, acc = 0;
    uint16_t white = calLo[i];
    for (uint8_t b = 0; b < 64; b++) {
      acc += calHist[i][b];
      if (acc >= need) {
        white = (uint16_t)(b * 64 + 32);
        break;
      }
    }
    if (white < calLo[i]) white = calLo[i];
    calLo[i] = white;   // reported as "white" below
    int32_t span = (int32_t)calHi[i] - (int32_t)white;
    c.valid[i] = span >= MIN_CAL_RANGE;
    // margins so white noise reads 0 and real black reliably reads 1000
    c.lo[i] = (uint16_t)(white + (span > 0 ? span * 15 / 100 : 0));
    c.hi[i] = (uint16_t)(calHi[i] - (span > 0 ? span * 10 / 100 : 0));
    if (c.hi[i] <= c.lo[i]) c.valid[i] = 0;
  }
  // A8 (digital): black reads HIGH, like the analog channels. In a proper sweep
  // it is HIGH well under half the time; HIGH most of the time means the robot
  // was held in the air (no reflection reads as black), so A8 is ignored.
  uint32_t lows = calSamples - calHigh;
  uint32_t minSeen = calSamples / 50 + 1;   // each level for >= 2% of the sweep
  c.valid[DIGITAL_CH] = calHigh >= minSeen && lows >= minSeen && calHigh < lows;
  c.digitalBlack = HIGH;
  c.lo[DIGITAL_CH] = 0;
  c.hi[DIGITAL_CH] = 1;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (c.valid[i]) nValid++;
    if (i >= 2 && i <= 5 && c.valid[i]) nMid++;
  }
  c.ok = nValid >= 5 && nMid >= 3;

  Serial.println("=== CALIBRATION RESULTS ===");
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (i == DIGITAL_CH) {
      Serial.printf("A%d GPIO%-2d digital  black %lu%% of the sweep  %s\n", 8 - i, SENSOR_PIN[i],
                    (unsigned long)(calSamples ? calHigh * 100 / calSamples : 0),
                    c.valid[i] ? "OK"
                    : (calHigh >= lows ? "IGNORED (black most of the time: keep the robot ON the surface)"
                                       : "IGNORED (never switched)"));
    } else {
      Serial.printf("A%d GPIO%-2d white=%4u black=%4u range=%4d  %s\n", 8 - i, SENSOR_PIN[i],
                    calLo[i], calHi[i], (int)calHi[i] - (int)calLo[i],
                    c.valid[i] ? "OK" : "IGNORED (range too small)");
    }
  }
  Serial.printf("Usable sensors: %u/8 (centre four: %u/4)\n", nValid, nMid);

  if (c.ok) {
    if (!c.valid[3] || !c.valid[4]) {
      Serial.println("NOTE: a centre sensor (A5/A4) is ignored. The robot will keep the line under");
      Serial.println("      its neighbour instead. Fix that sensor's wire if you can.");
    }
    cal = c;
    updateUsable();
    prefs.putBytes("cal", &cal, sizeof(cal));
    Serial.println("CALIBRATION SAVED. Put the robot on the line and tap BOOT to run.");
    setState(ST_IDLE, millis());
    if (nValid == NUM_SENSORS) {
      signalPulses(1);
    } else {
      // 2 wiggles: runs, but a sensor is ignored -> check wiring/height, recalibrate
      Serial.println("WARNING: some sensors are IGNORED (see above). The robot will run, but");
      Serial.println("         check that sensor's wire and recalibrate with a full sweep.");
      signalPulses(2);
    }
  } else {
    Serial.println("CALIBRATION FAILED - previous calibration kept. Sweep the whole bar across the line.");
    setState(ST_IDLE, millis());
    signalPulses(3);
  }
}

// =====================================
// STATE MACHINE
// =====================================

static bool inRecovery() {
  return state == ST_BRAKE || state == ST_TURN || state == ST_UNWIND || state == ST_GAP || state == ST_SEARCH;
}

static bool isRunning() {
  return state == ST_FOLLOW || inRecovery();
}

static void setState(State s, uint32_t nowMs) {
  if (s == ST_FOLLOW && state != ST_FOLLOW) followSinceMs = nowMs;
  state = s;
  stateMs = nowMs;
  foundTicks = 0;
}

static void arm(uint32_t nowMs) {
  if (!cal.ok) {
    Serial.println("Not calibrated: hold BOOT 1 s (or type cal) first.");
    signalPulses(3);
    return;
  }
  armUntilMs = nowMs + START_DELAY_MS;
  Serial.println("ARMED - starting...");
  setState(ST_ARMED, nowMs);
}

static void startRun(const Frame &f, uint32_t nowMs) {
  if (!f.seen) {
    Serial.println("No line under the sensors - not starting.");
    setState(ST_IDLE, nowMs);
    signalPulses(3);
    return;
  }
  memset(&stats, 0, sizeof(stats));
  stats.startMs = nowMs;
  stats.reason = "running";
  logHead = 0;
  logCount = 0;
  base = (float)S.baseCorner;
  prevErr = heldErr = lastSeenErr = f.pos - centerPos;
  dFilt = 0;
  lostTicks = 0;
  straightMs = 0;
  crossMs = 0;
  latchSide = 0;
  recoveryMs = 0;
  turnScale = 1.0f;
  motorDir[0] = motorDir[1] = 99;
  digitalWrite(STBY, HIGH);
  setState(ST_FOLLOW, nowMs);
}

static void halt(const char *reason, uint32_t nowMs) {
  brakeMotors();
  stats.durationMs = nowMs - stats.startMs;
  stats.reason = reason;
  setState(ST_HALT, nowMs);
}

static void resumeFollow(const Frame &f, uint32_t nowMs) {
  prevErr = heldErr = lastSeenErr = f.pos - centerPos;
  dFilt = 0;
  lostTicks = 0;
  straightMs = 0;
  crossMs = 0;
  latchSide = 0;
  turnScale = 1.0f;
  if (base > S.baseCorner) base = (float)S.baseCorner;
  setState(ST_FOLLOW, nowMs);
}

// Decide what kind of line loss this is: corner, overshoot, or gap.
static void onLineLost(uint32_t nowMs) {
  int8_t side = 0;
  bool latchFresh = latchSide != 0 && (nowMs - latchMs) <= LATCH_MS;
  bool farOtherSide = sgn(lastSeenErr) == -latchSide && absi(lastSeenErr) >= LATCH_OVERRIDE_ERR;
  if (latchFresh && !farOtherSide) side = latchSide;           // corner / fork seen just before
  else if (lastSeenErr <= -EDGE_ERR) side = -1;                // line left through an edge
  else if (lastSeenErr >= EDGE_ERR) side = 1;

  if (side == 0) {                                             // vanished while centred: gap
    gapSpeed = clampf(base, (float)S.baseMin, (float)S.gapPwm);
    stats.gaps++;
    setState(ST_GAP, nowMs);
    return;
  }
  turnSide = side;
  brakeDurMs = (uint32_t)((float)S.brakeMs * base / 150.0f);
  if (brakeDurMs >= 5) {
    stats.brakes++;
    setState(ST_BRAKE, nowMs);
  } else {
    enterTurn(side, nowMs);
  }
}

static void enterTurn(int8_t side, uint32_t nowMs) {
  turnSide = side;
  trackPos = side < 0 ? 0 : 7000;   // the line will come in from this edge
  if (side < 0) stats.turnsL++;
  else stats.turnsR++;
  setState(ST_TURN, nowMs);
}

static void enterSearch(int8_t dir, uint32_t nowMs) {
  searchDir = dir != 0 ? dir : -1;
  searchPhase = 0;
  trackPos = searchDir < 0 ? 0 : 7000;
  stats.searches++;
  setState(ST_SEARCH, nowMs);
}

static void tickFollow(const Frame &f, uint32_t nowMs, float dtMs) {
  if (!f.seen) {
    if (++lostTicks >= LOST_CONFIRM) onLineLost(nowMs);
    return;   // keep the last wheel command while confirming
  }
  lostTicks = 0;
  if (nowMs - followSinceMs >= SOLID_FOLLOW_MS) recoveryMs = 0;

  // all black for a long time: finish box or robot picked up
  if (f.cross) {
    crossMs += dtMs;
    if (crossMs >= S.allBlackStopMs && nowMs - stats.startMs >= RUN_GRACE_MS) {
      halt("all black (finish box or lifted)", nowMs);
      return;
    }
  } else {
    crossMs = 0;
  }

  // Remember corner geometry in case the line disappears next.
  // The FIRST side indication wins: a side branch or a second line appears at
  // one edge before anything else. Once the lines merge near a vertex the
  // picture is ambiguous (the merged blob can touch either edge), so later
  // indications may refresh the remembered side but never flip it.
  bool latchFresh = latchSide != 0 && nowMs - latchMs <= LATCH_MS;
  splitTicks = f.split ? splitTicks + 1 : 0;
  int8_t sideSeen = f.branch ? f.branch : (splitTicks >= 2 ? f.split : 0);
  if (f.cross) {
    latchSide = (int8_t)S.junctionTurn;
    latchMs = nowMs;
  } else if (sideSeen != 0 && (!latchFresh || sideSeen == latchSide)) {
    latchSide = sideSeen;
    latchMs = nowMs;
  }
  bool cornerNear = f.cross || f.branch || f.split ||
                    (latchSide != 0 && nowMs - latchMs <= LATCH_MS);

  // error: hold the pre-crossing value while every sensor is black
  int32_t err;
  if (f.cross) {
    err = heldErr;
  } else {
    err = f.pos - centerPos;
    heldErr = err;
    lastSeenErr = err;
  }

  float dRaw = (float)(err - prevErr) / dtMs;
  dFilt += D_ALPHA * (dRaw - dFilt);
  prevErr = err;

  // speed: boost on straights, slow in curves and near corners
  int32_t aerr = absi(err);
  if (aerr < STRAIGHT_ERR) straightMs += dtMs;
  else straightMs = 0;
  float target = (straightMs >= (float)S.boostDelayMs) ? (float)S.baseBoost : (float)S.baseCruise;
  target *= 1.0f - S.slowGain * clampf((float)aerr / 3500.0f, 0.0f, 1.0f);
  if (cornerNear && target > S.baseCorner) target = (float)S.baseCorner;
  if (target < S.baseMin) target = (float)S.baseMin;
  if (target < base) base = target;
  else base = fminf(target, base + (float)S.accel * dtMs / 10.0f);

  // steering
  float u = S.kp * (float)err + S.kd * dFilt;
  float left = base + u;
  float right = base - u;
  float cap = (float)PWM_LIMIT / S.rightScale;
  float top = fmaxf(left, right);
  if (top > cap) {            // keep the steering difference, lower both
    left -= top - cap;
    right -= top - cap;
  }
  left = fmaxf(left, (float)-S.maxReverse);
  right = fmaxf(right, (float)-S.maxReverse);
  drive(left, right);
}

static void tickBrake(const Frame &f, uint32_t nowMs) {
  brakeMotors();
  foundTicks = f.seen ? foundTicks + 1 : 0;
  if (foundTicks >= FOUND_CONFIRM) resumeFollow(f, nowMs);
  else if (nowMs - stateMs >= brakeDurMs) enterTurn(turnSide, nowMs);
}

static void tickTurn(const Frame &f, uint32_t nowMs) {
  pivot(turnSide, (int)((float)S.turnPwm * turnScale));
  // The new line sweeps in from the turn-side edge toward the centre; hand
  // over once it has come within the window (or already swept past centre on
  // a fast pivot). Needs a solid black reading: a faint edge glimpse is not it.
  bool inWindow = false;
  if (f.seen && f.mask != 0) {
    int32_t e = f.pos - centerPos;
    inWindow = turnSide < 0 ? e >= -S.turnExitErr : e <= S.turnExitErr;
  }
  foundTicks = inWindow ? foundTicks + 1 : 0;
  if (foundTicks >= FOUND_CONFIRM) {
    if (S.unwindMs > 0) setState(ST_UNWIND, nowMs);
    else resumeFollow(f, nowMs);
  } else if (nowMs - stateMs >= (uint32_t)S.turnTimeoutMs) {
    halt("turn timeout: line not found", nowMs);
  }
}

// Brief opposite pivot: the robot's spin would otherwise carry the long
// sensor nose straight past the line it just found.
static void tickUnwind(const Frame &f, uint32_t nowMs) {
  pivot((int8_t)-turnSide, (int)((float)S.turnPwm * turnScale));
  bool centred = f.seen && absi(f.pos - centerPos) <= 700;
  if (centred || nowMs - stateMs >= (uint32_t)S.unwindMs) {
    if (f.seen) {
      resumeFollow(f, nowMs);
    } else {
      // slipped out anyway: pivot back toward where it was last seen, slower
      // each time so a back-and-forth overshoot dies out instead of repeating
      turnScale = fmaxf(0.5f, turnScale * 0.7f);
      enterTurn(trackPos < centerPos ? -1 : 1, nowMs);
    }
  }
}

static void tickGap(const Frame &f, uint32_t nowMs) {
  drive(gapSpeed, gapSpeed);
  foundTicks = f.seen ? foundTicks + 1 : 0;
  if (foundTicks >= FOUND_CONFIRM) {
    resumeFollow(f, nowMs);
  } else if (nowMs - stateMs >= (uint32_t)S.gapMs) {
    enterSearch(sgn(lastSeenErr), nowMs);
  }
}

static void tickSearch(const Frame &f, uint32_t nowMs) {
  static const uint8_t PHASE_MULT[3] = {1, 2, 1};
  int8_t dir = (searchPhase == 1) ? (int8_t)-searchDir : searchDir;
  pivot(dir, S.turnPwm);
  foundTicks = f.seen ? foundTicks + 1 : 0;
  if (foundTicks >= FOUND_CONFIRM) {
    resumeFollow(f, nowMs);
    return;
  }
  if (nowMs - stateMs >= (uint32_t)S.searchMs * PHASE_MULT[searchPhase]) {
    searchPhase++;
    if (searchPhase >= 3) {
      halt("line lost: search failed", nowMs);
      return;
    }
    stateMs = nowMs;
    trackPos = (searchPhase == 1) ? (searchDir < 0 ? 7000 : 0) : (searchDir < 0 ? 0 : 7000);
  }
}

// =====================================
// BUTTON (BOOT / GPIO0)
// =====================================

static BtnEvent pollButton(uint32_t nowMs) {
  bool raw = digitalRead(BUTTON_PIN) == LOW;
  if (raw != btnRaw) {
    btnRaw = raw;
    btnEdgeMs = nowMs;
  }
  if (nowMs - btnEdgeMs < 25 || raw == btnStable) {
    if (btnStable && !btnLongFired && nowMs - btnDownMs >= LONG_PRESS_MS) {
      btnLongFired = true;
      return BTN_LONG_HELD;
    }
    return BTN_NONE;
  }
  btnStable = raw;
  if (raw) {
    btnDownMs = nowMs;
    btnLongFired = false;
    return BTN_DOWN;
  }
  return btnLongFired ? BTN_LONG_RELEASED : BTN_SHORT;
}

// =====================================
// FLIGHT RECORDER
// =====================================

static void record(const Frame &f, uint32_t nowMs) {
  LogRec &r = logBuf[logHead];
  r.t = nowMs - stats.startMs;
  r.pos = f.seen ? f.pos : -1;
  r.err = (int16_t)prevErr;
  r.base = (int16_t)base;
  r.left = lastLeftCmd;
  r.right = lastRightCmd;
  r.state = (uint8_t)state;
  r.mask = f.mask;
  logHead = (uint16_t)((logHead + 1) % LOG_N);
  if (logCount < LOG_N) logCount++;
}

static void dumpLog() {
  Serial.println("t_ms,state,pos,err,base,left,right,sensors(A8..A1)");
  uint16_t start = (uint16_t)((logHead + LOG_N - logCount) % LOG_N);
  for (uint16_t k = 0; k < logCount; k++) {
    const LogRec &r = logBuf[(start + k) % LOG_N];
    char bits[9];
    for (uint8_t i = 0; i < 8; i++) bits[i] = (r.mask & (1u << i)) ? '#' : '.';
    bits[8] = 0;
    Serial.printf("%lu,%s,%d,%d,%d,%d,%d,%s\n", (unsigned long)r.t, STATE_NAME[r.state], r.pos, r.err,
                  r.base, r.left, r.right, bits);
  }
  Serial.println("end of log");
}

static void printStats() {
  Serial.printf("Last run: %.2f s, stop reason: %s\n", stats.durationMs / 1000.0f,
                stats.reason ? stats.reason : "-");
  Serial.printf("  pivots L/R: %u/%u  brakes: %u  gaps: %u  searches: %u  max loop: %lu us\n",
                stats.turnsL, stats.turnsR, stats.brakes, stats.gaps, stats.searches,
                (unsigned long)stats.maxTickUs);
}

// =====================================
// SETTINGS / CALIBRATION STORAGE
// =====================================

static uint32_t defaultsHash() {
  Settings d;
  loadDefaults(d);
  const uint8_t *p = (const uint8_t *)&d;
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < sizeof(d); i++) {
    h ^= p[i];
    h *= 16777619u;
  }
  return h;
}

static void clampSettings() {
  for (uint8_t i = 0; i < NUM_PARAMS; i++) {
    const Param &p = PARAMS[i];
    if (p.isFloat) {
      float *v = (float *)p.ptr;
      if (!(*v >= p.lo && *v <= p.hi)) *v = clampf(*v, p.lo, p.hi);   // also catches NaN
    } else {
      int32_t *v = (int32_t *)p.ptr;
      *v = clampi(*v, (int)p.lo, (int)p.hi);
    }
  }
}

static void loadSettings() {
  uint32_t h = defaultsHash();
  Settings saved;
  memset(&saved, 0, sizeof(saved));
  size_t n = prefs.getBytes("set", &saved, sizeof(saved));
  loadDefaults(S);
  if (n == sizeof(saved) && saved.magic == SETTINGS_MAGIC && saved.defaultsHash == h) {
    S = saved;
    Serial.println("Settings: using values saved with 'save'.");
  } else if (n > 0) {
    Serial.println("Settings: code defaults changed since last 'save' -> using code defaults.");
  } else {
    Serial.println("Settings: using code defaults.");
  }
  S.magic = SETTINGS_MAGIC;
  S.defaultsHash = h;
  clampSettings();
}

static void saveSettings() {
  S.magic = SETTINGS_MAGIC;
  S.defaultsHash = defaultsHash();
  size_t n = prefs.putBytes("set", &S, sizeof(S));
  Serial.println(n == sizeof(S) ? "Settings saved." : "ERROR: settings not saved.");
}

static void loadCalib() {
  Calib c;
  memset(&c, 0, sizeof(c));
  size_t n = prefs.getBytes("cal", &c, sizeof(c));
  bool sane = n == sizeof(c) && c.magic == CALIB_MAGIC && c.ok;
  for (uint8_t i = 1; sane && i < NUM_SENSORS; i++) {
    if (c.valid[i] && c.hi[i] <= c.lo[i]) sane = false;
  }
  if (sane) {
    cal = c;
    Serial.println("Calibration: loaded from flash (hold BOOT 1 s to redo it at the venue).");
  } else {
    memset(&cal, 0, sizeof(cal));
    Serial.println("Calibration: NONE. Hold BOOT 1 s, release, sweep the robot across the line.");
  }
  updateUsable();
}

static void printSettings() {
  for (uint8_t i = 0; i < NUM_PARAMS; i++) {
    const Param &p = PARAMS[i];
    if (p.isFloat) Serial.printf("  %-15s %8.4f   %s\n", p.name, *(float *)p.ptr, p.help);
    else Serial.printf("  %-15s %8ld   %s\n", p.name, (long)*(int32_t *)p.ptr, p.help);
  }
}

static void printCalib() {
  if (!cal.ok) {
    Serial.println("No calibration.");
    return;
  }
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.printf("A%d GPIO%-2d lo=%4u hi=%4u %s\n", 8 - i, SENSOR_PIN[i], cal.lo[i], cal.hi[i],
                  cal.valid[i] ? "OK" : "IGNORED");
  }
}

// =====================================
// SERIAL COMMANDS (only while stopped)
// =====================================

static void pollSerial() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) return;
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = 0;
        cmdLen = 0;
        handleCommand(cmdBuf);
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = (char)c;
    }
  }
}

static void handleCommand(char *line) {
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  if (!strcmp(cmd, "help")) {
    Serial.println("Commands (robot must be stopped):");
    Serial.println("  show                 list settings");
    Serial.println("  set <name> <value>   change a setting (lost at power off unless saved)");
    Serial.println("  save                 keep settings in flash");
    Serial.println("  defaults             back to the values in the code");
    Serial.println("  cal                  start a 5 s calibration sweep");
    Serial.println("  calshow              print stored calibration");
    Serial.println("  run                  start (same as a BOOT tap)");
    Serial.println("  sens | raw           live sensor view (any key stops)");
    Serial.println("  stats | dump         last run summary | full log as CSV");
    Serial.println("  motors               wheel direction test (LIFT THE ROBOT)");
    Serial.println("  pivot <ms>           pivot left for <ms> to measure turn rate");
  } else if (!strcmp(cmd, "show")) {
    printSettings();
  } else if (!strcmp(cmd, "set")) {
    char *name = strtok(NULL, " \t");
    char *val = strtok(NULL, " \t");
    if (!name || !val) {
      Serial.println("usage: set <name> <value>");
      return;
    }
    for (uint8_t i = 0; i < NUM_PARAMS; i++) {
      const Param &p = PARAMS[i];
      if (strcmp(name, p.name) != 0) continue;
      char *end = NULL;
      float x = strtof(val, &end);
      if (end == val || *end != 0) {
        Serial.printf("'%s' is not a number (use a dot, e.g. 0.03)\n", val);
        return;
      }
      if (!(x >= p.lo && x <= p.hi)) {
        Serial.printf("%s must be between %g and %g\n", p.name, p.lo, p.hi);
        return;
      }
      if (p.isFloat) {
        *(float *)p.ptr = x;
        Serial.printf("%s = %.4f  (type save to keep it)\n", p.name, *(float *)p.ptr);
      } else {
        *(int32_t *)p.ptr = (int32_t)lroundf(x);
        Serial.printf("%s = %ld  (type save to keep it)\n", p.name, (long)*(int32_t *)p.ptr);
      }
      return;
    }
    Serial.println("unknown setting - type show");
  } else if (!strcmp(cmd, "save")) {
    saveSettings();
  } else if (!strcmp(cmd, "defaults")) {
    loadDefaults(S);
    S.magic = SETTINGS_MAGIC;
    S.defaultsHash = defaultsHash();
    Serial.println("Code defaults restored (type save to keep them).");
  } else if (!strcmp(cmd, "cal")) {
    startCalibration(millis());
  } else if (!strcmp(cmd, "calshow")) {
    printCalib();
  } else if (!strcmp(cmd, "run")) {
    arm(millis());
  } else if (!strcmp(cmd, "sens")) {
    liveView(false);
  } else if (!strcmp(cmd, "raw")) {
    liveView(true);
  } else if (!strcmp(cmd, "stats")) {
    printStats();
  } else if (!strcmp(cmd, "dump")) {
    dumpLog();
  } else if (!strcmp(cmd, "motors")) {
    motorTest();
  } else if (!strcmp(cmd, "pivot")) {
    char *val = strtok(NULL, " \t");
    pivotTest(val ? atoi(val) : 300);
  } else {
    Serial.println("unknown command - type help");
  }
}

static void liveView(bool rawMode) {
  Serial.println(rawMode ? "raw ADC A8..A1 (A8 is 0/1). Any key or BOOT stops."
                         : "normalised A8..A1 | pos | pattern. Any key or BOOT stops.");
  while (Serial.available() > 0) Serial.read();
  delay(300);   // let go of the button
  uint32_t t0 = millis();
  while (millis() - t0 < 30000) {
    Frame f;
    readSensors(f);
    analyse(f);
    for (uint8_t i = 0; i < NUM_SENSORS; i++) Serial.printf("%5d", rawMode ? f.raw[i] : f.v[i]);
    if (!rawMode) {
      Serial.printf(" | %s", f.seen ? "" : "NO LINE");
      if (f.seen) Serial.printf("pos=%4d", f.pos);
      if (f.cross) Serial.print(" CROSS");
      if (f.branch) Serial.print(f.branch < 0 ? " BRANCH-L" : " BRANCH-R");
      if (f.split) Serial.print(f.split < 0 ? " FORK-L" : " FORK-R");
    }
    Serial.println();
    delay(100);
    if (Serial.available() > 0 || digitalRead(BUTTON_PIN) == LOW) break;
  }
  while (Serial.available() > 0) Serial.read();
  // a BOOT press used to leave the view must not also start a run
  while (digitalRead(BUTTON_PIN) == LOW) delay(10);
  delay(50);
  btnRaw = btnStable = btnLongFired = false;
  trackPos = centerPos;
}

static void motorTest() {
  Serial.println("Motor test in 2 s - LIFT THE ROBOT. Order: left fwd, right fwd, left back, right back.");
  delay(2000);
  digitalWrite(STBY, HIGH);
  const int P = 90;
  drive(P, 0);  delay(500); brakeMotors(); delay(300);
  drive(0, P);  delay(500); brakeMotors(); delay(300);
  drive(-P, 0); delay(500); brakeMotors(); delay(300);
  drive(0, -P); delay(500); brakeMotors(); delay(300);
  motorsOff();
  Serial.println("Done. Each wheel should have turned forward, then backward, one at a time.");
}

static void pivotTest(int ms) {
  ms = clampi(ms, 50, 2000);
  Serial.printf("Pivot LEFT at turnPwm=%ld for %d ms in 1 s...\n", (long)S.turnPwm, ms);
  delay(1000);
  digitalWrite(STBY, HIGH);
  pivot(-1, S.turnPwm);
  delay(ms);
  brakeMotors();
  delay(300);
  motorsOff();
  Serial.println("Done. Estimate the angle turned (see README: setting turnTimeoutMs).");
}

// =====================================
// SETUP
// =====================================

void setup() {
  Serial.begin(115200);

  // Motors: driver disabled until a run starts
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  setMotor(0, 0);
  setMotor(1, 0);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) pinMode(SENSOR_PIN[i], INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  // Wi-Fi and Bluetooth are never started: GPIO12/2/15 are on ADC2.

  for (uint8_t i = 1; i < NUM_SENSORS; i++) analogRead(SENSOR_PIN[i]);   // first read sets up the ADC

  delay(200);
  Serial.println();
  Serial.println("=== LFR COMPETITION FIRMWARE (nCrypt 2026) ===");
  prefs.begin("lfr", false);
  loadSettings();
  loadCalib();
  Serial.println("Tap BOOT = run/stop | hold BOOT 1 s = calibrate | type help for commands");

  nextTickUs = micros();
  lastTickUs = nextTickUs;
}

// =====================================
// MAIN LOOP: fixed 1 kHz tick
// =====================================

void loop() {
  while ((int32_t)(micros() - nextTickUs) < 0) {
  }
  uint32_t tickStartUs = micros();
  nextTickUs += LOOP_US;
  if ((int32_t)(tickStartUs - nextTickUs) > (int32_t)LOOP_US) nextTickUs = tickStartUs + LOOP_US;
  float dtMs = (float)(tickStartUs - lastTickUs) / 1000.0f;
  lastTickUs = tickStartUs;
  dtMs = clampf(dtMs, 0.25f, 5.0f);
  uint32_t nowMs = millis();
  tickCount++;

  BtnEvent ev = pollButton(nowMs);
  if (ev == BTN_DOWN) btnSwallow = false;
  else if (btnSwallow) ev = BTN_NONE;   // rest of a press that already stopped/cancelled

  Frame f;
  memset(&f, 0, sizeof(f));
  if (state != ST_CAL) {
    readSensors(f);
    analyse(f);
  }

  if (isRunning()) {
    uint32_t runMs = nowMs - stats.startMs;
    if (inRecovery()) recoveryMs += dtMs;
    if (ev == BTN_DOWN) {
      btnSwallow = true;
      halt("button", nowMs);
    } else if (runMs >= (uint32_t)S.runTimeoutS * 1000u) {
      halt("run time limit", nowMs);
    } else if (inRecovery() && recoveryMs > RECOVERY_LIMIT_MS) {
      halt("recovery took too long", nowMs);
    }
  }

  switch (state) {
    case ST_IDLE:
      if (haltLockout && nowMs - idleSinceHaltMs >= 700) haltLockout = false;
      if (ev == BTN_DOWN && haltLockout) {
        btnSwallow = true;   // a late "stop" press after the robot already stopped itself
        ev = BTN_NONE;
      }
      if (ev == BTN_SHORT) arm(nowMs);
      else if (ev == BTN_LONG_HELD) Serial.println("Release BOOT to start calibration...");
      else if (ev == BTN_LONG_RELEASED) startCalibration(nowMs);
      else pollSerial();
      break;
    case ST_ARMED:
      if (ev == BTN_DOWN) {
        btnSwallow = true;
        Serial.println("Start cancelled.");
        setState(ST_IDLE, nowMs);
      } else if ((int32_t)(nowMs - armUntilMs) >= 0) {
        startRun(f, nowMs);
      }
      break;
    case ST_CAL:
      tickCalibration(nowMs);
      break;
    case ST_FOLLOW: tickFollow(f, nowMs, dtMs); break;
    case ST_BRAKE:  tickBrake(f, nowMs); break;
    case ST_TURN:   tickTurn(f, nowMs); break;
    case ST_UNWIND: tickUnwind(f, nowMs); break;
    case ST_GAP:    tickGap(f, nowMs); break;
    case ST_SEARCH: tickSearch(f, nowMs); break;
    case ST_HALT:
      if (ev == BTN_DOWN) btnSwallow = true;   // a stop press landing while it brakes
      brakeMotors();
      if (nowMs - stateMs >= HALT_BRAKE_MS) {
        motorsOff();
        setState(ST_IDLE, nowMs);
        idleSinceHaltMs = nowMs;
        haltLockout = true;
        Serial.println();
        printStats();
        Serial.println("Type dump for the full log.");
      }
      break;
  }

  if (isRunning() || state == ST_HALT) {
    if ((tickCount & 3) == 0) record(f, nowMs);
    uint32_t used = micros() - tickStartUs;
    if (used > stats.maxTickUs) stats.maxTickUs = used;
  }
}

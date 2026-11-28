// =====================================================================
// LFR_Safe  —  SAFE FALLBACK
//
// This is YOUR original code with only these changes:
//   1. Line lost  -> pivot toward the side the line left (corner / curve)
//                    or drive straight briefly (gap), instead of stopping.
//                    Bounded: gives up and stops after TURN_TIMEOUT_MS.
//   2. Calibration sweep averages 2 reads per sample (no noise spikes in "black").
//   3. Loop runs at a fixed 5 ms period (same rate as before, but steady).
//   4. BOOT button: press = stop, press again = restart (1 s later).
//   5. All sensors black for 400 ms (finish box / robot lifted) -> stop.
// Same PD gains, same speeds, same 100/106 calibration, same wiring.
// Flow is unchanged: power on -> calibrate (white, then sweep) -> runs.
// =====================================================================

#include <Arduino.h>

// =====================================
// TB6612FNG MOTOR DRIVER
// ORIGINAL WIRING
// =====================================

#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 18
#define BIN2 19

#define STBY 23

#define BUTTON_PIN 0   // on-board BOOT button (active LOW)

// =====================================
// ORIGINAL SMART ELEX WIRING
// LEFT TO RIGHT: A8 A7 A6 A5 A4 A3 A2 A1
// =====================================

const int sensorPins[8] = {
  22, 33, 32, 34, 35, 12, 2, 15
};

// GPIO22 is digital-only.
// The other 7 are read as analog.
// Wi-Fi must remain OFF.

// =====================================
// MOTOR CALIBRATION
// =====================================

const int LEFT_BASE = 100;
const int RIGHT_BASE = 106;

const int MAX_PWM = 165;

// Both motors previously needed reversing
const bool LEFT_REVERSED = true;
const bool RIGHT_REVERSED = true;

// =====================================
// PD STEERING SETTINGS
// =====================================

float Kp = 0.022;
float Kd = 0.045;

// Minimum calibrated ADC difference
const int MIN_SENSOR_RANGE = 150;

// =====================================
// LINE-LOSS RECOVERY SETTINGS (new)
// =====================================

const unsigned long LOOP_US = 5000;        // 5 ms, like the old delay(5)
const int TURN_SPEED = 90;                 // pivot PWM (inner wheel reverses)
const unsigned long TURN_TIMEOUT_MS = 1200; // give up and stop after this
const unsigned long GAP_MS = 350;          // line vanished while centred: go straight (~12 cm)
const int GAP_SPEED = 90;
const unsigned long EDGE_MEMORY_MS = 400;  // an edge sensor seeing black is remembered this long
const float EDGE_ERROR = 1500;             // |error| that means the line left by the side
const float TURN_EXIT_ERROR = 2000;        // pivot ends when the line is this close to centre
const unsigned long ALL_BLACK_STOP_MS = 400;
const unsigned long START_GRACE_MS = 1500; // no all-black stop right after starting

// =====================================
// SENSOR CALIBRATION DATA
// =====================================

int whiteValue[8] = {0};
int blackValue[8] = {0};

bool sensorValid[8] = {false};

int sensorStrength[8] = {0};

// A8 is digital because GPIO22
int a8White = 0;
bool a8Switched = false;

float lastError = 0;
float filteredDerivative = 0;

unsigned long lastPrint = 0;

// =====================================
// RECOVERY STATE (new)
// =====================================

enum Mode { MODE_FOLLOW, MODE_GAP, MODE_TURN, MODE_STOPPED };

Mode mode = MODE_FOLLOW;
unsigned long modeStart = 0;
int turnSide = -1;              // -1 left, +1 right
int edgeSide = 0;
unsigned long edgeTime = 0;
unsigned long allBlackSince = 0;
unsigned long runStart = 0;
unsigned long nextLoopUs = 0;
int foundCount = 0;
bool lastButton = false;

// =====================================
// MOTOR FUNCTIONS
// =====================================

void setMotor(
  int pwmPin,
  int in1,
  int in2,
  int speed,
  bool reversed
) {

  speed = constrain(
    speed, -MAX_PWM, MAX_PWM
  );

  if (reversed) {
    speed = -speed;
  }

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }
  else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  analogWrite(pwmPin, abs(speed));
}

void motors(int left, int right) {

  setMotor(
    PWMA, AIN1, AIN2,
    left, LEFT_REVERSED
  );

  setMotor(
    PWMB, BIN1, BIN2,
    right, RIGHT_REVERSED
  );
}

void stopMotors() {
  motors(0, 0);
}

// Pivot in place keeping the 100/106 balance: side -1 = left
void pivot(int side) {
  int left = TURN_SPEED;
  int right = (TURN_SPEED * RIGHT_BASE) / LEFT_BASE;
  if (side < 0) {
    motors(-left, right);
  } else {
    motors(left, -right);
  }
}

// =====================================
// AUTOMATIC SENSOR CALIBRATION
// =====================================

void calibrateSensors() {

  Serial.println();
  Serial.println("=== SENSOR CALIBRATION ===");

  Serial.println(
    "Keep all sensors over WHITE!"
  );

  delay(2000);

  // Capture average white values
  long totals[8] = {0};

  a8White = digitalRead(sensorPins[0]);

  for (int n = 0; n < 40; n++) {

    for (int i = 1; i < 8; i++) {
      totals[i] += analogRead(sensorPins[i]);
    }

    delay(5);
  }

  for (int i = 1; i < 8; i++) {

    whiteValue[i] = totals[i] / 40;

    blackValue[i] = whiteValue[i];
  }

  whiteValue[0] = a8White;

  Serial.println("WHITE CAPTURED!");

  Serial.println(
    "Now sweep sensors over BLACK and WHITE!"
  );

  delay(1000);

  unsigned long start = millis();

  // Scan for 8 seconds
  while (millis() - start < 8000) {

    // A8 digital switching test
    if (digitalRead(sensorPins[0]) != a8White) {
      a8Switched = true;
    }

    // Analog sensors A7 to A1 (2 reads averaged against noise spikes)
    for (int i = 1; i < 8; i++) {

      int value = (analogRead(sensorPins[i]) + analogRead(sensorPins[i])) / 2;

      // Your A7-A4 readings showed
      // black produces HIGHER values.
      if (value > blackValue[i]) {
        blackValue[i] = value;
      }
    }

    delay(3);
  }

  // ==================================
  // VALIDATE SENSORS
  // ==================================

  sensorValid[0] = a8Switched;

  int validCount = a8Switched ? 1 : 0;

  for (int i = 1; i < 8; i++) {

    int difference =
      blackValue[i] - whiteValue[i];

    sensorValid[i] =
      difference >= MIN_SENSOR_RANGE;

    if (sensorValid[i]) {
      validCount++;
    }
  }

  Serial.println();
  Serial.println("=== CALIBRATION RESULTS ===");

  for (int i = 0; i < 8; i++) {

    Serial.print("A");
    Serial.print(8 - i);

    Serial.print(" GPIO");
    Serial.print(sensorPins[i]);

    Serial.print(" WHITE=");
    Serial.print(whiteValue[i]);

    Serial.print(" BLACK=");
    Serial.print(
      i == 0 ? (a8Switched ? !a8White : a8White)
             : blackValue[i]
    );

    Serial.print(" STATUS=");

    Serial.println(
      sensorValid[i] ? "OK" : "IGNORED"
    );
  }

  Serial.print("USABLE SENSORS: ");
  Serial.println(validCount);

  // Refuse to drive if calibration fails
  if (validCount < 4) {

    Serial.println(
      "ERROR: NOT ENOUGH SENSORS!"
    );

    stopMotors();

    while (true) {
      delay(1000);
    }
  }

  Serial.println("CALIBRATION FINISHED");
  Serial.println("Place robot on the line!");

  delay(4000);
}

// =====================================
// READ SENSOR STRENGTH
// =====================================

int getStrength(int i) {

  if (!sensorValid[i]) {
    return 0;
  }

  // A8 digital-only channel
  if (i == 0) {

    int state = digitalRead(sensorPins[0]);

    return state != a8White ? 1000 : 0;
  }

  // Analog channels
  int raw = analogRead(sensorPins[i]);

  int range =
    blackValue[i] - whiteValue[i];

  if (range < MIN_SENSOR_RANGE) {
    return 0;
  }

  long strength = map(
    raw,
    whiteValue[i],
    blackValue[i],
    0,
    1000
  );

  return constrain((int)strength, 0, 1000);
}

// =====================================
// CALCULATE LINE POSITION
// =====================================

float readLine() {

  long weightedSum = 0;
  long total = 0;

  for (int i = 0; i < 8; i++) {

    int strength = getStrength(i);

    sensorStrength[i] = strength;

    // Ignore weak reflectance changes
    if (strength < 250) {
      continue;
    }

    int weight = strength - 200;

    // A8 = 0
    // A7 = 1000
    // A6 = 2000
    // ...
    // A1 = 7000

    weightedSum +=
      (long)weight * i * 1000;

    total += weight;
  }

  if (total < 250) {
    return -1; // No line found
  }

  return (float)weightedSum / total;
}

// =====================================
// MODES (new)
// =====================================

void setMode(Mode m) {
  mode = m;
  modeStart = millis();
  foundCount = 0;
}

void stopRobot(const char *reason) {
  stopMotors();
  setMode(MODE_STOPPED);
  Serial.print("STOPPED: ");
  Serial.println(reason);
  Serial.println("Press BOOT to run again.");
}

void resumeFollowing(float position) {
  lastError = position - 3500.0;
  filteredDerivative = 0;
  setMode(MODE_FOLLOW);
}

void startTurn(int side) {
  turnSide = side;
  setMode(MODE_TURN);
}

// Line just disappeared: corner, overshoot or gap?
void lineLost() {
  unsigned long now = millis();
  if (edgeSide != 0 && now - edgeTime <= EDGE_MEMORY_MS) {
    startTurn(edgeSide);
  } else if (lastError <= -EDGE_ERROR) {
    startTurn(-1);
  } else if (lastError >= EDGE_ERROR) {
    startTurn(1);
  } else {
    setMode(MODE_GAP);
  }
}

// =====================================
// SETUP
// =====================================

void setup() {

  Serial.begin(115200);

  // Motors
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, LOW);

  stopMotors();

  // Sensor pins
  for (int i = 0; i < 8; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  analogReadResolution(12);

  // Do not start Wi-Fi.
  // ADC2 GPIO12, GPIO2 and GPIO15
  // require Wi-Fi to stay disabled.

  calibrateSensors();

  // Enable motor driver
  digitalWrite(STBY, HIGH);

  runStart = millis();
  setMode(MODE_FOLLOW);
  nextLoopUs = micros();

  Serial.println("LFR STARTED! (press BOOT to stop)");
}

// =====================================
// MAIN LINE FOLLOWING LOOP
// =====================================

void loop() {

  // fixed 5 ms period
  while ((long)(micros() - nextLoopUs) < 0) {
  }
  nextLoopUs += LOOP_US;
  if ((long)(micros() - nextLoopUs) > (long)LOOP_US) {
    nextLoopUs = micros() + LOOP_US;
  }

  unsigned long now = millis();

  // BOOT button: stop / restart
  bool button = digitalRead(BUTTON_PIN) == LOW;
  bool pressed = button && !lastButton;
  lastButton = button;

  if (pressed) {
    if (mode == MODE_STOPPED) {
      Serial.println("Restarting in 1 s...");
      delay(1000);
      lastButton = digitalRead(BUTTON_PIN) == LOW;
      runStart = millis();
      lastError = 0;
      filteredDerivative = 0;
      allBlackSince = 0;
      edgeSide = 0;
      setMode(MODE_FOLLOW);
      nextLoopUs = micros();
      return;
    }
    stopRobot("button");
    return;
  }

  if (mode == MODE_STOPPED) {
    stopMotors();
    return;
  }

  float position = readLine();

  // remember which outermost sensor last saw black (corner / branch side).
  // Only A8 and A1: the line itself often sits on A7/A2 in tight sections.
  bool leftEdge = sensorStrength[0] >= 500;
  bool rightEdge = sensorStrength[7] >= 500;
  if (leftEdge && !rightEdge) {
    edgeSide = -1;
    edgeTime = now;
  } else if (rightEdge && !leftEdge) {
    edgeSide = 1;
    edgeTime = now;
  } else if (leftEdge && rightEdge) {
    edgeSide = 0;   // crossing: no preferred side
  }

  // all black for a while: finish box or robot lifted
  int blackCount = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorStrength[i] >= 500) blackCount++;
  }
  if (blackCount >= 7) {
    if (allBlackSince == 0) allBlackSince = now;
    if (now - allBlackSince >= ALL_BLACK_STOP_MS && now - runStart >= START_GRACE_MS) {
      stopRobot("all black (finish box or lifted)");
      return;
    }
  } else {
    allBlackSince = 0;
  }

  // ==================================
  // RECOVERY MODES
  // ==================================

  if (mode == MODE_GAP) {
    if (position >= 0) {
      if (++foundCount >= 2) resumeFollowing(position);
    } else {
      foundCount = 0;
    }
    if (mode == MODE_GAP) {
      motors(GAP_SPEED, (GAP_SPEED * RIGHT_BASE) / LEFT_BASE);
      if (now - modeStart >= GAP_MS) {
        // line really ended (finish / long gap): stop like the original did,
        // instead of pivoting onto the line behind and driving back
        stopRobot("line ended");
      }
      return;
    }
  }

  if (mode == MODE_TURN) {
    // hand back only once the line is within 2 sensors of the centre,
    // otherwise the PD (no reverse) cannot hold it and loses it again
    if (position >= 0 && fabs(position - 3500.0) <= TURN_EXIT_ERROR) {
      if (++foundCount >= 2) resumeFollowing(position);
    } else {
      foundCount = 0;
    }
    if (mode == MODE_TURN) {
      pivot(turnSide);
      if (now - modeStart >= TURN_TIMEOUT_MS) {
        stopRobot("line not found");
      }
      return;
    }
  }

  // ==================================
  // LINE LOST
  // ==================================

  if (position < 0) {
    lineLost();
    return;
  }

  // ==================================
  // PD CONTROL
  // ==================================

  float error = position - 3500.0;

  float derivative =
    error - lastError;

  // Smooth sudden sensor changes
  filteredDerivative =
    0.65 * filteredDerivative +
    0.35 * derivative;

  float correction =
    Kp * error +
    Kd * filteredDerivative;

  correction = constrain(
    correction, -100.0f, 100.0f
  );

  lastError = error;

  // ==================================
  // MOTOR SPEED CORRECTION
  // ==================================

  // Uses your tested 100 / 106 balance

  int leftSpeed = constrain(
    (int)(LEFT_BASE + correction),
    0,
    MAX_PWM
  );

  int rightSpeed = constrain(
    (int)(RIGHT_BASE - correction),
    0,
    MAX_PWM
  );

  motors(leftSpeed, rightSpeed);

  // ==================================
  // SERIAL DEBUGGING
  // ==================================

  if (millis() - lastPrint > 150) {

    Serial.print("POS=");
    Serial.print(position, 0);

    Serial.print(" ERROR=");
    Serial.print(error, 0);

    Serial.print(" LEFT=");
    Serial.print(leftSpeed);

    Serial.print(" RIGHT=");
    Serial.print(rightSpeed);

    Serial.print(" SENSORS: ");

    for (int i = 0; i < 8; i++) {
      Serial.print(sensorStrength[i]);
      Serial.print(" ");
    }

    Serial.println();

    lastPrint = millis();
  }
}

// =====================================================================
// LFR_Simple90_Slow  —  SAFE / ACCURATE VERSION
// Identical to LFR_Simple90 except the base speed is much lower
// (75 / 80 instead of 100 / 106, same left/right balance) so it
// overshoots 90-degree turns far less.
//
// If the wheels hum but don't move, or it stalls in curves:
// raise LEFT_BASE to 80 and RIGHT_BASE to 85.
//
// Everything is identical to your original (calibration, PD, speeds,
// 100/106, delay(5), serial prints) EXCEPT what happens when the line is
// lost:
//   original: stop and wait
//   now:      spin toward the side the line was last seen on until the
//             line comes back, then carry on with your normal PD.
//             If it is not found within LOST_TIMEOUT_MS -> stop and wait
//             (exactly like the original).
// Only 3 new settings, at "90-DEGREE TURN FIX" below.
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

const int LEFT_BASE = 75;    // was 100
const int RIGHT_BASE = 80;   // was 106 (same 1.06 balance)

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
// 90-DEGREE TURN FIX
// =====================================

// Spin speed when the line is lost (inner wheel backward, outer forward).
// Overshoots the line while spinning back? -> lower it (e.g. 70).
// Spins too slowly / stalls?               -> raise it (e.g. 110).
const int TURN_SPEED = 55;

// Line missing for less than this -> just keep going straight (straight-line dropouts).
const unsigned long LOST_CONFIRM_MS = 40;

// Only spin if the line was clearly off to one side within this time
// (= a real corner). Otherwise go straight a little, then stop like the original.
const unsigned long SIDE_MEMORY_MS = 400;

// Go-straight time when the line vanished while centred.
const unsigned long STRAIGHT_MS = 300;

// Stop the wheels this long before spinning, so it doesn't slide past.
const unsigned long BRAKE_MS = 80;

// Line must be at least this far off-centre to count as "it went that way".
const float SIDE_ERROR = 800;

// Give up and stop (like the original) if the line isn't found in this time.
const unsigned long LOST_TIMEOUT_MS = 1500;

int lastSide = 0;               // -1 = line was last on the LEFT, +1 = RIGHT
unsigned long lastSideTime = 0; // when the line was last clearly off-centre
unsigned long lostSince = 0;
bool wasLost = false;
int lostAction = 0;             // 0 = undecided, 1 = corner spin, 2 = straight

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

    // Analog sensors A7 to A1
    for (int i = 1; i < 8; i++) {

      int value = analogRead(sensorPins[i]);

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

  analogReadResolution(12);

  // Do not start Wi-Fi.
  // ADC2 GPIO12, GPIO2 and GPIO15
  // require Wi-Fi to stay disabled.

  calibrateSensors();

  // Enable motor driver
  digitalWrite(STBY, HIGH);

  Serial.println("LFR STARTED!");
}

// =====================================
// MAIN LINE FOLLOWING LOOP
// =====================================

void loop() {

  float position = readLine();

  // ==================================
  // LINE LOST
  // ==================================

  if (position < 0) {

    unsigned long now = millis();

    if (!wasLost) {
      wasLost = true;
      lostSince = now;
      lostAction = 0;
    }

    unsigned long lostFor = now - lostSince;

    // Short dropout (e.g. on a straight): keep going straight, don't spin.
    if (lostFor < LOST_CONFIRM_MS) {
      motors(LEFT_BASE, RIGHT_BASE);
      delay(5);
      return;
    }

    // Decide once: corner (line was clearly off to one side just before)
    // or straight-ahead loss.
    if (lostAction == 0) {
      bool recentSide = lastSide != 0 && (lostSince - lastSideTime) <= SIDE_MEMORY_MS;
      lostAction = recentSide ? 1 : 2;
    }

    // Line vanished while centred: go straight a bit, then stop (original).
    if (lostAction == 2) {
      if (lostFor < LOST_CONFIRM_MS + STRAIGHT_MS) {
        motors(LEFT_BASE, RIGHT_BASE);
        delay(5);
        return;
      }
    }

    // Corner: brake briefly, then spin slowly toward the side the line went.
    if (lostAction == 1 && lostFor < LOST_TIMEOUT_MS) {

      if (lostFor < LOST_CONFIRM_MS + BRAKE_MS) {
        stopMotors();
        delay(5);
        return;
      }

      int turnRight = (TURN_SPEED * RIGHT_BASE) / LEFT_BASE;

      if (lastSide < 0) {
        motors(-TURN_SPEED, turnRight);   // spin LEFT
      } else {
        motors(TURN_SPEED, -turnRight);   // spin RIGHT
      }

      if (millis() - lastPrint > 200) {
        Serial.println(lastSide < 0 ? "LINE LOST - SPINNING LEFT" : "LINE LOST - SPINNING RIGHT");
        lastPrint = millis();
      }

      delay(5);
      return;
    }

    // not found in time (or no idea which side): stop, like the original
    stopMotors();

    filteredDerivative = 0;

    if (millis() - lastPrint > 200) {
      Serial.println("LINE LOST - STOPPED");
      lastPrint = millis();
    }

    delay(5);
    return;
  }

  // ==================================
  // PD CONTROL
  // ==================================

  float error = position - 3500.0;

  // NEW: just found the line again after a spin -> start PD fresh
  if (wasLost) {
    wasLost = false;
    lastError = error;
    filteredDerivative = 0;
  }

  // NEW: remember which side the line is on when it is clearly off-centre
  if (error <= -SIDE_ERROR) {
    lastSide = -1;
    lastSideTime = millis();
  } else if (error >= SIDE_ERROR) {
    lastSide = 1;
    lastSideTime = millis();
  }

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

  delay(5);
}

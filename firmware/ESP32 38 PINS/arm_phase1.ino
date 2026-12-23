
/*
  ARM Phase 1 - Updated Firmware
  ESP32 DevKit (38-pin)

  J1/J2: TB6600 Stepper Drivers
  J3/J4: PCA9685 Servo Driver
  Gripper: MG995

  J3/J4:
  Default speed = 2
  Default interval = 20ms

  Speed command:
  SERVO_SPEED,3,20

  HOME:
  J1/J2 home using limit switches
  J3 = +90 degrees
  J4 = -90 degrees
  GRIP = OPEN
*/

#include <Arduino.h>
#include <Wire.h>
#include <AccelStepper.h>
#include <Adafruit_PWMServoDriver.h>

// PIN MAP
static const int J1_STEP = 25, J1_DIR = 26, J1_ENA = 27;
static const int J2_STEP = 13, J2_DIR = 14, J2_ENA = 23;

static const int J1_LOW_SW = 32, J1_HIGH_SW = 33;
static const int J2_LOW_SW = 4, J2_HIGH_SW = 17;

static const int I2C_SDA = 18, I2C_SCL = 19;

// MECHANICS
static const float MOTOR_FULL_STEPS = 200.0f;
static const float MICROSTEPS = 32.0f;
static const float REDUCTION = 5.0f;

static const float STEPS_PER_DEG =
  MOTOR_FULL_STEPS * MICROSTEPS * REDUCTION / 360.0f;

static const int J1_DIR_SIGN = 1;
static const int J2_DIR_SIGN = 1;

static const int J1_HOME_SIGN = -1;
static const int J2_HOME_SIGN = -1;

static const bool ENABLE_LEVEL = LOW;
static const bool DISABLE_LEVEL = HIGH;

static const float J1_MIN = 0, J1_MAX = 360;
static const float J2_MIN = -75, J2_MAX = 75;
static const float J3_MIN = -90, J3_MAX = 90;
static const float J4_MIN = -90, J4_MAX = 90;

static const float MAX_SPEED_STEPS_S = 700;
static const float ACCEL_STEPS_S2 = 300;
static const float HOME_SPEED_STEPS_S = 250;

static const long HOME_MAX_TRAVEL_STEPS =
  (long)(STEPS_PER_DEG * 400);

// PCA9685
static const uint8_t CH_J3 = 0;
static const uint8_t CH_J4 = 1;
static const uint8_t CH_GRIP = 2;

static const float PCA_FREQ = 50.0f;

static const int SERVO_MIN_US = 600;
static const int SERVO_MAX_US = 2400;

// J3/J4 SPEED SETTINGS
int servoStepUs = 15;
unsigned long servoStepIntervalMs = 20;

// GRIPPER CALIBRATION
static const int GRIP_OPEN_US = 1500;
static const int GRIP_CLOSE_US = 2200;

static const int GRIP_STEP_US = 5;
static const unsigned long GRIP_STEP_INTERVAL_MS = 20;

// OBJECTS
AccelStepper stepper1(AccelStepper::DRIVER, J1_STEP, J1_DIR);
AccelStepper stepper2(AccelStepper::DRIVER, J2_STEP, J2_DIR);

Adafruit_PWMServoDriver pca(0x40);

// POSITIONS
float j1Deg = 0;
float j2Deg = J2_MIN;
float j3Deg = 0;
float j4Deg = 0;
float gripDeg = 90;

// STATES
bool homed1 = false;
bool homed2 = false;

bool hold1 = false;
bool hold2 = false;

bool faulted = false;

// SERVO SMOOTH MOVEMENT
int j3CurrentUs = 1500;
int j3TargetUs = 1500;

int j4CurrentUs = 1500;
int j4TargetUs = 1500;

unsigned long lastJointServoStepMs = 0;

// GRIPPER SMOOTH MOVEMENT
int gripCurrentUs = GRIP_OPEN_US;
int gripTargetUs = GRIP_OPEN_US;

unsigned long lastGripStepMs = 0;

// SWITCH
bool pressed(int pin) {
  return digitalRead(pin) == LOW;
}

// PCA9685 CONVERSION
uint16_t usToTicks(int us) {
  return (uint16_t)constrain(
    (long)us * 4096L / 20000L,
    0L, 4095L
  );
}

void writeServoPulse(uint8_t ch, int us) {
  us = constrain(us, SERVO_MIN_US, SERVO_MAX_US);
  pca.setPWM(ch, 0, usToTicks(us));
}

// ANGLE TO PWM
int angleToPulseUs(float angle,
                   float minAngle,
                   float maxAngle) {

  angle = constrain(angle, minAngle, maxAngle);

  return (int)lroundf(
    SERVO_MIN_US +
    (angle - minAngle) *
    (SERVO_MAX_US - SERVO_MIN_US) /
    (maxAngle - minAngle)
  );
}

// GRIPPER TARGET
void setGripperTarget() {
  int logicalGrip = (int)lroundf(
    constrain(gripDeg, 90.0f, 180.0f)
  );

  gripTargetUs = (int)map(
    logicalGrip, 90, 180,
    GRIP_OPEN_US, GRIP_CLOSE_US
  );
}

// SMOOTH JOINT SERVO UPDATE
void updateOneJointServo(
  int &currentUs,
  int targetUs,
  uint8_t channel
) {

  if (currentUs == targetUs) return;

  if (currentUs < targetUs) {
    currentUs = min(
      currentUs + servoStepUs,
      targetUs
    );
  } else {
    currentUs = max(
      currentUs - servoStepUs,
      targetUs
    );
  }

  writeServoPulse(channel, currentUs);
}

void updateJointServosSmooth() {

  unsigned long now = millis();

  if (now - lastJointServoStepMs <
      servoStepIntervalMs) return;

  lastJointServoStepMs = now;

  updateOneJointServo(
    j3CurrentUs, j3TargetUs, CH_J3
  );

  updateOneJointServo(
    j4CurrentUs, j4TargetUs, CH_J4
  );
}

// GRIPPER UPDATE
void updateGripperSmooth() {

  unsigned long now = millis();

  if (gripCurrentUs == gripTargetUs) return;

  if (now - lastGripStepMs <
      GRIP_STEP_INTERVAL_MS) return;

  lastGripStepMs = now;

  if (gripCurrentUs < gripTargetUs) {
    gripCurrentUs = min(
      gripCurrentUs + GRIP_STEP_US,
      gripTargetUs
    );
  } else {
    gripCurrentUs = max(
      gripCurrentUs - GRIP_STEP_US,
      gripTargetUs
    );
  }

  writeServoPulse(CH_GRIP, gripCurrentUs);
}

// APPLY SERVO TARGETS
void applyServos() {

  j3TargetUs = angleToPulseUs(
    j3Deg, J3_MIN, J3_MAX
  );

  j4TargetUs = angleToPulseUs(
    j4Deg, J4_MIN, J4_MAX
  );

  setGripperTarget();
}

// STEPPER ENABLE
void enableDrivers(bool en) {

  digitalWrite(
    J1_ENA,
    en ? ENABLE_LEVEL : DISABLE_LEVEL
  );

  digitalWrite(
    J2_ENA,
    en ? ENABLE_LEVEL : DISABLE_LEVEL
  );
}

// STOP
void stopSteppers() {

  hold1 = false;
  hold2 = false;

  stepper1.stop();
  stepper2.stop();

  stepper1.moveTo(stepper1.currentPosition());
  stepper2.moveTo(stepper2.currentPosition());
}

// POSITION REPORT
void report() {

  Serial.printf(
    "POS,J1,%.3f,J2,%.3f,J3,%.3f,J4,%.3f,GRIP,%.1f,HOMED,%d,%d,FAULT,%d\n",
    j1Deg, j2Deg, j3Deg, j4Deg,
    gripDeg, homed1, homed2, faulted
  );
}

// FAULT
void faultStop(const char *why) {

  faulted = true;

  stopSteppers();
  enableDrivers(false);

  Serial.printf("ERR,%s\n", why);
}

// HOMING AXIS
bool homeAxis(
  AccelStepper &st,
  int swLow,
  int swHigh,
  int sign,
  bool isJ1
) {

  int enaPin = isJ1 ? J1_ENA : J2_ENA;

  digitalWrite(enaPin, ENABLE_LEVEL);

  const long backoffSteps =
    (long)(STEPS_PER_DEG * 2.0f);

  const long homeCoordinateSteps = isJ1
    ? 0L
    : lroundf(
        J2_MIN * STEPS_PER_DEG * J2_DIR_SIGN
      );

  if (!pressed(swLow)) {

    st.setMaxSpeed(HOME_SPEED_STEPS_S);
    st.setSpeed(sign * HOME_SPEED_STEPS_S);

    long start = st.currentPosition();

    while (
      !pressed(swLow) &&
      labs(st.currentPosition() - start) <
      HOME_MAX_TRAVEL_STEPS
    ) {

      if (pressed(swHigh)) {
        faultStop("opposite_limit_during_home");
        return false;
      }

      st.runSpeed();
      delay(1);
    }

    if (!pressed(swLow)) {
      faultStop("home_switch_not_found");
      return false;
    }
  }

  st.setCurrentPosition(homeCoordinateSteps);

  st.move(-sign * backoffSteps);

  unsigned long t0 = millis();

  while (
    st.distanceToGo() != 0 &&
    millis() - t0 < 15000UL
  ) {

    if (pressed(swHigh)) {
      faultStop("opposite_limit_during_backoff");
      return false;
    }

    st.run();
    delay(1);
  }

  if (st.distanceToGo() != 0) {
    faultStop("home_backoff_timeout");
    return false;
  }

  if (isJ1) {
    j1Deg = 0;
    homed1 = true;
  } else {
    j2Deg = J2_MIN + 2;
    homed2 = true;
  }

  return true;
}

// HOME ALL
void doHome() {

  faulted = false;
  homed1 = false;
  homed2 = false;

  stopSteppers();
  enableDrivers(true);

  Serial.println("INFO,HOMING");

  bool a = homeAxis(
    stepper1,
    J1_LOW_SW,
    J1_HIGH_SW,
    J1_HOME_SIGN,
    true
  );

  bool b = a && homeAxis(
    stepper2,
    J2_LOW_SW,
    J2_HIGH_SW,
    J2_HOME_SIGN,
    false
  );

  if (a && b) {

    j1Deg = 2;
    j2Deg = J2_MIN + 2;

    // J3/J4 HOME POSITIONS
    j3Deg = 90;
    j4Deg = -90;

    // GRIPPER OPEN
    gripDeg = 90;

    applyServos();

    Serial.println("OK,HOME");
  }

  report();
}

// STEPPER LIMIT CHECK
bool axisAllowed(int axis, float target) {

  if (axis == 1)
    return target >= J1_MIN && target <= J1_MAX;

  if (axis == 2)
    return target >= J2_MIN && target <= J2_MAX;

  return false;
}

// MOVE STEPPER
void moveAxis(
  int axis,
  float delta,
  bool continuous
) {

  if (
    faulted ||
    (axis == 1 && !homed1) ||
    (axis == 2 && !homed2)
  ) {
    Serial.println("ERR,not_homed_or_faulted");
    return;
  }

  AccelStepper &st =
    axis == 1 ? stepper1 : stepper2;

  float &deg =
    axis == 1 ? j1Deg : j2Deg;

  int sign =
    axis == 1 ? J1_DIR_SIGN : J2_DIR_SIGN;

  float target = continuous
    ? (delta > 0
       ? (axis == 1 ? J1_MAX : J2_MAX)
       : (axis == 1 ? J1_MIN : J2_MIN))
    : deg + delta;

  if (!axisAllowed(axis, target)) {
    Serial.println("ERR,joint_limit");
    return;
  }

  long targetSteps =
    st.currentPosition() +
    lroundf(delta * STEPS_PER_DEG * sign);

  if (continuous) {
    targetSteps =
      lroundf(target * STEPS_PER_DEG * sign);
  }

  st.setMaxSpeed(MAX_SPEED_STEPS_S);
  st.setAcceleration(ACCEL_STEPS_S2);
  st.moveTo(targetSteps);

  if (axis == 1) {
    hold1 = continuous;
  } else {
    hold2 = continuous;
  }

  if (!continuous) deg = target;
}

// SERIAL COMMANDS
void processLine(String line) {

  line.trim();

  if (!line.length()) return;

  if (line == "HOME") {
    doHome();
    return;
  }

  if (line == "STOP") {
    stopSteppers();
    Serial.println("OK,STOP");
    return;
  }

  if (line == "POS") {
    report();
    return;
  }

  if (line == "RELEASE,J1") {
    hold1 = false;
    stepper1.stop();
    return;
  }

  if (line == "RELEASE,J2") {
    hold2 = false;
    stepper2.stop();
    return;
  }

  // J3/J4 SPEED COMMAND
  // Example: SERVO_SPEED,3,20

  if (line.startsWith("SERVO_SPEED,")) {

    int comma = line.indexOf(',', 12);

    if (comma < 0) {
      Serial.println("ERR,bad_servo_speed");
      return;
    }

    int newStepUs =
      line.substring(12, comma).toInt();

    unsigned long newIntervalMs =
      (unsigned long)line.substring(comma + 1).toInt();

    if (
      newStepUs < 1 || newStepUs > 50 ||
      newIntervalMs < 5 || newIntervalMs > 200
    ) {
      Serial.println("ERR,servo_speed_range");
      return;
    }

    servoStepUs = newStepUs;
    servoStepIntervalMs = newIntervalMs;

    Serial.printf(
      "OK,SERVO_SPEED,%d,%lu\n",
      servoStepUs,
      servoStepIntervalMs
    );

    return;
  }

  // J1/J2 JOG
  if (line.startsWith("JOG,")) {

    int a1 = line.indexOf(',', 4);

    if (a1 < 0) {
      Serial.println("ERR,bad_jog");
      return;
    }

    String axisName = line.substring(4, a1);

    if (axisName != "J1" && axisName != "J2") {
      Serial.println("ERR,unknown_axis");
      return;
    }

    int axis = axisName == "J1" ? 1 : 2;

    float delta =
      line.substring(a1 + 1).toFloat();

    moveAxis(axis, delta, false);

    return;
  }

  // J1/J2 HOLD
  if (line.startsWith("HOLD,")) {

    int a1 = line.indexOf(',', 5);
    int a2 = a1 < 0 ? -1 : line.indexOf(',', a1 + 1);

    if (a1 < 0 || a2 < 0) {
      Serial.println("ERR,bad_hold");
      return;
    }

    String axisName = line.substring(5, a1);

    if (axisName != "J1" && axisName != "J2") {
      Serial.println("ERR,unknown_axis");
      return;
    }

    int axis = axisName == "J1" ? 1 : 2;

    float direction =
      line.substring(a1 + 1, a2).toFloat();

    float speedDeg =
      line.substring(a2 + 1).toFloat();

    if (speedDeg <= 0) speedDeg = 1;

    moveAxis(axis, direction * speedDeg, true);

    return;
  }

  // SERVO COMMAND
  // SERVO,J3,45
  // SERVO,J4,-45
  // SERVO,GRIP,180

  if (line.startsWith("SERVO,")) {

    int c1 = line.indexOf(',', 6);

    if (c1 < 0) {
      Serial.println("ERR,bad_servo");
      return;
    }

    String joint = line.substring(6, c1);

    float v = line.substring(c1 + 1).toFloat();

    if (joint == "J3") {
      j3Deg = constrain(v, J3_MIN, J3_MAX);
    }
    else if (joint == "J4") {
      j4Deg = constrain(v, J4_MIN, J4_MAX);
    }
    else if (joint == "GRIP") {
      gripDeg = constrain(v, 90.0f, 180.0f);
    }
    else {
      Serial.println("ERR,unknown_servo");
      return;
    }

    applyServos();
    report();

    return;
  }

  Serial.println("ERR,unknown_command");
}

// SETUP
void setup() {

  Serial.begin(115200);

  pinMode(J1_ENA, OUTPUT);
  pinMode(J2_ENA, OUTPUT);

  pinMode(J1_LOW_SW, INPUT_PULLUP);
  pinMode(J1_HIGH_SW, INPUT_PULLUP);

  pinMode(J2_LOW_SW, INPUT_PULLUP);
  pinMode(J2_HIGH_SW, INPUT_PULLUP);

  enableDrivers(false);

  Wire.begin(I2C_SDA, I2C_SCL);

  pca.begin();
  pca.setPWMFreq(PCA_FREQ);

  stepper1.setMaxSpeed(MAX_SPEED_STEPS_S);
  stepper1.setAcceleration(ACCEL_STEPS_S2);

  stepper2.setMaxSpeed(MAX_SPEED_STEPS_S);
  stepper2.setAcceleration(ACCEL_STEPS_S2);

  // STARTUP: J3/J4 = 0 DEGREES

  j3Deg = 0;
  j4Deg = 0;
  gripDeg = 90;

  j3CurrentUs = j3TargetUs =
    angleToPulseUs(j3Deg, J3_MIN, J3_MAX);

  j4CurrentUs = j4TargetUs =
    angleToPulseUs(j4Deg, J4_MIN, J4_MAX);

  writeServoPulse(CH_J3, j3CurrentUs);
  writeServoPulse(CH_J4, j4CurrentUs);

  // GRIPPER OPEN

  gripCurrentUs = GRIP_OPEN_US;
  gripTargetUs = GRIP_OPEN_US;

  writeServoPulse(CH_GRIP, gripCurrentUs);

  applyServos();

  Serial.println("READY,ARM_PHASE1");
  Serial.printf("INFO,STEPS_PER_DEG,%.4f\n", STEPS_PER_DEG);

  Serial.println("INFO,GRIP_OPEN_US,1500,GRIP_CLOSE_US,2300");

  Serial.println("INFO,SERVO_SPEED_DEFAULT,2,20");
}

// MAIN LOOP
void loop() {

  if (Serial.available()) {

    String line = Serial.readStringUntil('\n');

    processLine(line);
  }

  // Smooth servo movement

  updateJointServosSmooth();

  // Smooth gripper movement

  updateGripperSmooth();

  if (!faulted) {

    // J1 LIMITS

    if (
      pressed(J1_HIGH_SW) &&
      stepper1.distanceToGo() > 0
    ) {
      stepper1.stop();
      hold1 = false;
    }

    if (
      pressed(J1_LOW_SW) &&
      stepper1.distanceToGo() < 0
    ) {
      stepper1.stop();
      hold1 = false;
    }

    // J2 LIMITS

    if (
      pressed(J2_HIGH_SW) &&
      stepper2.distanceToGo() > 0
    ) {
      stepper2.stop();
      hold2 = false;
    }

    if (
      pressed(J2_LOW_SW) &&
      stepper2.distanceToGo() < 0
    ) {
      stepper2.stop();
      hold2 = false;
    }

    // RUN STEPPERS

    stepper1.run();
    stepper2.run();

    if (!hold1 && stepper1.distanceToGo() == 0) {
      j1Deg =
        stepper1.currentPosition() /
        STEPS_PER_DEG / J1_DIR_SIGN;
    }

    if (!hold2 && stepper2.distanceToGo() == 0) {
      j2Deg =
        stepper2.currentPosition() /
        STEPS_PER_DEG / J2_DIR_SIGN;
    }
  }
}

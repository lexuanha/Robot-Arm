#include <Arduino.h>
#include <math.h>
#include <stdio.h>

#include "config.h"

namespace {
unsigned long previousRgbMillis = 0;
bool rgbLedOn = false;
uint32_t stepHalfPeriodUs = DEFAULT_STEP_HALF_PERIOD_US;
uint32_t diagnosticJogSteps = INITIAL_DIAGNOSTIC_JOG_STEPS;
uint32_t xPositionFromHomeSteps = 0;
uint32_t yPositionFromHomeSteps = 0;
bool xHomed = false;
bool yHomed = false;
bool zHomeDirectionKnown = false;
bool zHomeDirHigh = false;
bool zHomed = false;
bool zAxisLocked = false;
float zPositionDegrees = 0.0f;
int32_t zPositionSteps = 0;
bool gripperServoReady = false;
bool gripperServoCommanded = false;
float gripperServoDegrees = 90.0f;
bool homeAbortRequested = false;
portMUX_TYPE homeInterruptMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t pendingHomeInterrupts = 0;
bool motorCommandsLocked = true;
bool collectingCartesianCommand = false;
bool cartesianCommandOverflow = false;
char cartesianCommandLine[48] = {};
size_t cartesianCommandLength = 0;
bool collectingZCommand = false;
char zCommandLine[24] = {};
size_t zCommandLength = 0;
bool collectingGripperCommand = false;
bool gripperCommandOverflow = false;
char gripperCommandLine[24] = {};
size_t gripperCommandLength = 0;

struct PlanarPose {
  float reachMm;
  float heightMm;
  float sideRadiusMm;
  float xLinkAngleRad;
  float yLinkAngleRad;
};

struct HomeSwitchState {
  const char* axis;
  uint8_t pin;
  uint8_t stableLevel;
  uint8_t candidateLevel;
  unsigned long candidateSince;
};

HomeSwitchState homeSwitches[] = {
  {"X", X_HOME_PIN, LOW, LOW, 0},
  {"Y", Y_HOME_PIN, LOW, LOW, 0},
  {"Z", Z_HOME_PIN, LOW, LOW, 0},
};

void IRAM_ATTR onXHomeInterrupt() {
  portENTER_CRITICAL_ISR(&homeInterruptMux);
  pendingHomeInterrupts |= 0x01;
  portEXIT_CRITICAL_ISR(&homeInterruptMux);
}

void IRAM_ATTR onYHomeInterrupt() {
  portENTER_CRITICAL_ISR(&homeInterruptMux);
  pendingHomeInterrupts |= 0x02;
  portEXIT_CRITICAL_ISR(&homeInterruptMux);
}

void IRAM_ATTR onZHomeInterrupt() {
  portENTER_CRITICAL_ISR(&homeInterruptMux);
  pendingHomeInterrupts |= 0x04;
  portEXIT_CRITICAL_ISR(&homeInterruptMux);
}

void printHomeSwitchState(const HomeSwitchState& homeSwitch) {
  const bool active = homeSwitch.stableLevel == HIGH;
  Serial.printf("HOME %s %s\n",
                homeSwitch.axis,
                active ? "ACTIVE" : "RELEASED");
}

void setupHomeSwitches() {
  const uint8_t pins[] = {X_HOME_PIN, Y_HOME_PIN, Z_HOME_PIN};
  void (*const handlers[])() = {
    onXHomeInterrupt,
    onYHomeInterrupt,
    onZHomeInterrupt,
  };

  for (size_t i = 0; i < (sizeof(homeSwitches) / sizeof(homeSwitches[0])); ++i) {
    pinMode(pins[i], INPUT_PULLUP);
    homeSwitches[i].stableLevel = digitalRead(pins[i]);
    homeSwitches[i].candidateLevel = homeSwitches[i].stableLevel;
    homeSwitches[i].candidateSince = millis();
    attachInterrupt(digitalPinToInterrupt(pins[i]), handlers[i], CHANGE);
  }

  for (const HomeSwitchState& homeSwitch : homeSwitches) {
    if (homeSwitch.stableLevel == HIGH) {
      Serial.printf("HOME %s ACTIVE at startup\n", homeSwitch.axis);
    }
  }
}

void handleHomeSwitches(unsigned long currentMillis) {
  uint8_t interruptEvents;
  portENTER_CRITICAL(&homeInterruptMux);
  interruptEvents = pendingHomeInterrupts;
  pendingHomeInterrupts = 0;
  portEXIT_CRITICAL(&homeInterruptMux);

  for (size_t i = 0; i < (sizeof(homeSwitches) / sizeof(homeSwitches[0])); ++i) {
    const uint8_t eventMask = static_cast<uint8_t>(1U << i);
    HomeSwitchState& homeSwitch = homeSwitches[i];
    if ((interruptEvents & eventMask) != 0) {
      homeSwitch.candidateLevel = digitalRead(homeSwitch.pin);
      homeSwitch.candidateSince = currentMillis;
    }

    const uint8_t reading = digitalRead(homeSwitch.pin);
    if (reading != homeSwitch.candidateLevel) {
      homeSwitch.candidateLevel = reading;
      homeSwitch.candidateSince = currentMillis;
    }

    if (reading != homeSwitch.stableLevel &&
        currentMillis - homeSwitch.candidateSince >= HOME_SWITCH_DEBOUNCE_MS) {
      homeSwitch.stableLevel = reading;
      printHomeSwitchState(homeSwitch);
    }
  }
}

void disableStepper() {
  digitalWrite(STEPPER_ENABLE_PIN, HIGH);
}

void enableStepper() {
  digitalWrite(STEPPER_ENABLE_PIN, LOW);
}

bool pollHomeAbort() {
  while (Serial.available()) {
    char key = static_cast<char>(Serial.read());
    if (key >= 'a' && key <= 'z') {
      key = static_cast<char>(key - ('a' - 'A'));
    }

    if (key == 'Q') {
      homeAbortRequested = true;
      return true;
    }
  }
  return false;
}

bool waitForHomeLevel(uint8_t homePin, bool active, uint32_t timeoutMs) {
  const uint8_t expectedLevel = active ? HIGH : LOW;
  const unsigned long startMillis = millis();
  unsigned long candidateSince = 0;
  bool candidateStarted = false;

  while (millis() - startMillis < timeoutMs) {
    if (pollHomeAbort()) {
      return false;
    }

    if (digitalRead(homePin) == expectedLevel) {
      if (!candidateStarted) {
        candidateSince = millis();
        candidateStarted = true;
      } else if (millis() - candidateSince >= HOME_SWITCH_DEBOUNCE_MS) {
        return true;
      }
    } else {
      candidateStarted = false;
    }

    delay(1);
  }
  return false;
}

void pulseAxis(uint8_t stepPin, uint32_t halfPeriodUs) {
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(halfPeriodUs);
  digitalWrite(stepPin, LOW);
  delayMicroseconds(halfPeriodUs);
}

uint32_t homeSeekHalfPeriodForPulse(uint32_t pulseIndex) {
  if (pulseIndex >= HOME_ACCEL_RAMP_STEPS) {
    return HOME_CRUISE_HALF_PERIOD_US;
  }

  const uint32_t periodRange = HOME_START_HALF_PERIOD_US
                             - HOME_CRUISE_HALF_PERIOD_US;
  return HOME_START_HALF_PERIOD_US
       - (periodRange * pulseIndex) / HOME_ACCEL_RAMP_STEPS;
}

bool backOffHomeSwitch(uint8_t stepPin, uint8_t dirPin, uint8_t homePin,
                       bool homeDirHigh, uint32_t maxSteps) {
  digitalWrite(dirPin, homeDirHigh ? LOW : HIGH);
  delayMicroseconds(2);

  for (uint32_t i = 0; i < maxSteps; ++i) {
    if (pollHomeAbort()) {
      return false;
    }
    if (digitalRead(homePin) == LOW &&
        waitForHomeLevel(homePin, false, HOME_INPUT_TIMEOUT_MS)) {
      return true;
    }
    pulseAxis(stepPin, HOME_CRUISE_HALF_PERIOD_US);
  }

  return digitalRead(homePin) == LOW &&
         waitForHomeLevel(homePin, false, HOME_INPUT_TIMEOUT_MS);
}

bool seekHomeSwitch(uint8_t stepPin, uint8_t dirPin, uint8_t homePin,
                    bool homeDirHigh, uint32_t maxSteps) {
  digitalWrite(dirPin, homeDirHigh ? HIGH : LOW);
  delayMicroseconds(2);

  for (uint32_t i = 0; i < maxSteps; ++i) {
    if (pollHomeAbort()) {
      return false;
    }
    if (digitalRead(homePin) == HIGH) {
      return waitForHomeLevel(homePin, true, HOME_INPUT_TIMEOUT_MS);
    }

    pulseAxis(stepPin, homeSeekHalfPeriodForPulse(i));
    if (digitalRead(homePin) == HIGH) {
      return waitForHomeLevel(homePin, true, HOME_INPUT_TIMEOUT_MS);
    }
  }
  return false;
}

void failHoming(const char* axis, bool& homed, const char* reason) {
  homed = false;
  Serial.printf("HOME %s THAT BAI: %s\n", axis, reason);
}

void homeAxis(const char* axis, uint8_t stepPin, uint8_t dirPin,
              uint8_t homePin, bool homeDirHigh, uint32_t maxSeekSteps,
              uint32_t& positionFromHomeSteps, bool& homed) {
  homed = false;
  homeAbortRequested = false;
  enableStepper();
  Serial.printf("Bat dau HOME %s cham; gioi han tim home %lu xung.\n",
                axis, static_cast<unsigned long>(maxSeekSteps));
  Serial.printf("Nhan Q de huy. Huong home %s.\n",
                homeDirHigh ? "DIR HIGH" : "DIR LOW");

  if (digitalRead(homePin) == HIGH) {
    Serial.printf("HOME %s active; lui cham toi da %lu xung.\n",
                  axis, static_cast<unsigned long>(HOME_BACKOFF_MAX_STEPS));
    if (!backOffHomeSwitch(stepPin, dirPin, homePin, homeDirHigh,
                           HOME_BACKOFF_MAX_STEPS)) {
      failHoming(axis, homed, homeAbortRequested ? "da huy boi Q" :
                 "cong tac khong nha sau khi back-off");
      return;
    }
  }

  if (!seekHomeSwitch(stepPin, dirPin, homePin, homeDirHigh, maxSeekSteps)) {
    failHoming(axis, homed, homeAbortRequested ? "da huy boi Q" :
               "khong gap cong tac trong gioi han xung hoac tin hieu khong on dinh");
    return;
  }

  Serial.printf("Da cham HOME %s; back-off de xac lap moc.\n", axis);
  if (!backOffHomeSwitch(stepPin, dirPin, homePin, homeDirHigh,
                         HOME_BACKOFF_MAX_STEPS)) {
    failHoming(axis, homed, homeAbortRequested ? "da huy boi Q" :
               "cong tac khong nha sau khi back-off");
    return;
  }

  Serial.printf("Tiep can HOME %s lan cuoi o toc do cham.\n", axis);
  if (!seekHomeSwitch(stepPin, dirPin, homePin, homeDirHigh,
                      HOME_REAPPROACH_MAX_STEPS)) {
    failHoming(axis, homed, homeAbortRequested ? "da huy boi Q" :
               "khong xac lap lai duoc cong tac sau back-off");
    return;
  }

  positionFromHomeSteps = 0;
  homed = true;
  Serial.printf("HOME %s THANH CONG; vi tri = 0 xung.\n", axis);
}

void homeX() {
  homeAxis("X", STEPPER_STEP_PIN, STEPPER_DIR_PIN, X_HOME_PIN,
           X_HOME_DIR_LEVEL == HIGH, X_HOME_MAX_SEEK_STEPS,
           xPositionFromHomeSteps, xHomed);
}

void homeY() {
  homeAxis("Y", Y_STEPPER_STEP_PIN, Y_STEPPER_DIR_PIN, Y_HOME_PIN,
           Y_HOME_DIR_LEVEL == HIGH, Y_HOME_MAX_SEEK_STEPS,
           yPositionFromHomeSteps, yHomed);
}

void homeZ() {
  if (zAxisLocked) {
    Serial.println("Tu choi HOME Z: dang o che do 2D, hay chuyen sang 3D truoc.");
    return;
  }

  uint32_t ignoredPosition = 0;
  zHomed = false;
  zPositionSteps = 0;
  zPositionDegrees = 0.0f;
  zHomeDirectionKnown = true;
  zHomeDirHigh = Z_HOME_DIR_LEVEL == HIGH;
  homeAxis("Z", Z_STEPPER_STEP_PIN, Z_STEPPER_DIR_PIN, Z_HOME_PIN,
           zHomeDirHigh, Z_HOME_MAX_SEEK_STEPS, ignoredPosition, zHomed);
  if (zHomed) {
    zPositionSteps = 0;
    zPositionDegrees = 0.0f;
  }
}

void setZAxisLocked(bool locked) {
  if (locked && (!xHomed || !yHomed)) {
    Serial.println("Tu choi che do 2D: can HOME X va Y truoc.");
    return;
  }

  zAxisLocked = locked;
  if (zAxisLocked) {
    enableStepper();
    if (zHomed) {
      Serial.printf("Che do dieu khien: 2D; Z KHOA tai %.1f do (driver dang giu).\n",
                    zPositionDegrees);
    } else {
      Serial.println("Che do dieu khien: 2D; Z KHOA tai vi tri hien tai (chua HOME).");
    }
  } else {
    Serial.println("Che do dieu khien: 3D; Z duoc phep quay.");
  }
}

bool zPositionWithinSoftLimits() {
  return zPositionSteps >= 0 &&
      zPositionSteps <= static_cast<int32_t>(Z_MAX_POSITION_STEPS);
}

void invalidateZPosition(const char* operation) {
  zHomed = false;
  Serial.printf("Dung %s: HOME Z ACTIVE ngoai quy trinh HOME; giu bo dem uoc tinh "
                "%ld xung, can HOME Z lai.\n",
                operation, static_cast<long>(zPositionSteps));
}

bool moveZToDegrees(float targetDegrees) {
  if (zAxisLocked) {
    Serial.println("Tu choi Z: truc dang khoa trong che do 2D.");
    return false;
  }
  if (!isfinite(targetDegrees) ||
      targetDegrees < Z_MIN_POSITION_DEGREES ||
      targetDegrees > Z_MAX_POSITION_DEGREES) {
    Serial.println("Tu choi Z: goc phai nam trong [0, 180] do.");
    return false;
  }
  if (!zHomed) {
    Serial.println("Tu choi Z: can HOME Z truoc.");
    return false;
  }
  if (!zPositionWithinSoftLimits()) {
    zHomed = false;
    Serial.println("Tu choi Z: bo dem vi tri vuot gioi han; HOME Z lai.");
    return false;
  }

  const int32_t targetSteps =
      static_cast<int32_t>(lroundf(targetDegrees * Z_STEPS_PER_DEGREE));
  const int32_t deltaSteps = targetSteps - zPositionSteps;
  if (deltaSteps == 0) {
    Serial.printf("Z da o %.1f do.\n", targetDegrees);
    return true;
  }

  const bool positiveAngle = deltaSteps > 0;
  const bool homeDirHigh = Z_HOME_DIR_LEVEL == HIGH;
  const bool dirHigh = positiveAngle ? !homeDirHigh : homeDirHigh;
  digitalWrite(Z_STEPPER_DIR_PIN, dirHigh ? HIGH : LOW);
  enableStepper();
  delayMicroseconds(2);

  const uint32_t stepCount = static_cast<uint32_t>(labs(deltaSteps));
  for (uint32_t i = 0; i < stepCount; ++i) {
    while (Serial.available()) {
      char key = static_cast<char>(Serial.read());
      if (key == 'Q' || key == 'q') {
        zPositionDegrees =
            zPositionSteps / Z_STEPS_PER_DEGREE;
        Serial.println("Da huy chuyen dong Z boi Q.");
        return false;
      }
    }

    if (positiveAngle && zPositionSteps >= Z_MAX_POSITION_STEPS) {
      Serial.println("Dung Z: vuot gioi han 180 do.");
      return false;
    }
    if (!positiveAngle && zPositionSteps <= 0) {
      Serial.println("Dung Z: vuot gioi han 0 do.");
      return false;
    }

    if (!positiveAngle && digitalRead(Z_HOME_PIN) == HIGH) {
      invalidateZPosition("Z");
      return false;
    }

    digitalWrite(Z_STEPPER_STEP_PIN, HIGH);
    delayMicroseconds(HOME_CRUISE_HALF_PERIOD_US);
    digitalWrite(Z_STEPPER_STEP_PIN, LOW);
    delayMicroseconds(HOME_CRUISE_HALF_PERIOD_US);
    zPositionSteps += positiveAngle ? 1 : -1;

    if (!positiveAngle && digitalRead(Z_HOME_PIN) == HIGH) {
      invalidateZPosition("Z");
      return false;
    }
  }

  zPositionDegrees = zPositionSteps / Z_STEPS_PER_DEGREE;
  Serial.printf("Z xong: %.1f do; %ld xung so voi home.\n",
                zPositionDegrees, static_cast<long>(zPositionSteps));
  return true;
}

bool writeGripperServoAngle(float targetDegrees) {
  const uint32_t pulseRangeUs =
      GRIPPER_SERVO_MAX_PULSE_US - GRIPPER_SERVO_MIN_PULSE_US;
  const uint32_t pulseWidthUs = GRIPPER_SERVO_MIN_PULSE_US +
      static_cast<uint32_t>(lroundf(
          targetDegrees / 180.0f * pulseRangeUs));
  const uint32_t maxDuty =
      (1UL << GRIPPER_SERVO_PWM_RESOLUTION_BITS) - 1;
  const uint32_t duty =
      pulseWidthUs * maxDuty / GRIPPER_SERVO_PWM_PERIOD_US;
  if (!ledcWrite(GRIPPER_SERVO_PIN, duty)) {
    Serial.println("Loi servo: khong ghi duoc PWM.");
    return false;
  }

  gripperServoDegrees = targetDegrees;
  gripperServoCommanded = true;
  return true;
}

bool setGripperServoAngle(float targetDegrees) {
  if (!isfinite(targetDegrees) ||
      targetDegrees < GRIPPER_SERVO_MIN_DEGREES ||
      targetDegrees > GRIPPER_SERVO_MAX_DEGREES) {
    Serial.println("Tu choi servo: goc phai nam trong [5, 100] do.");
    return false;
  }
  if (!gripperServoReady) {
    Serial.println("Loi servo: PWM GPIO khong san sang.");
    return false;
  }

  if (!gripperServoCommanded) {
    if (!writeGripperServoAngle(gripperServoDegrees)) {
      return false;
    }
  }

  while (fabsf(targetDegrees - gripperServoDegrees) > 0.01f) {
    while (Serial.available()) {
      const char key = static_cast<char>(Serial.read());
      if (key == 'Q' || key == 'q') {
        Serial.printf("Servo gripper da huy o %.1f do.\n",
                      gripperServoDegrees);
        return false;
      }
    }

    const float difference = targetDegrees - gripperServoDegrees;
    delay(GRIPPER_SERVO_MOVE_STEP_INTERVAL_MS);
    while (Serial.available()) {
      const char key = static_cast<char>(Serial.read());
      if (key == 'Q' || key == 'q') {
        Serial.printf("Servo gripper da huy o %.1f do.\n",
                      gripperServoDegrees);
        return false;
      }
    }

    const float stepDegrees =
        fminf(fabsf(difference), GRIPPER_SERVO_MOVE_STEP_DEGREES);
    const float nextDegrees =
        gripperServoDegrees + copysignf(stepDegrees, difference);
    if (!writeGripperServoAngle(nextDegrees)) {
      return false;
    }
  }

  if (!writeGripperServoAngle(targetDegrees)) {
    return false;
  }
  Serial.printf("Servo gripper xong: %.1f do.\n", gripperServoDegrees);
  return true;
}

uint32_t diagnosticHalfPeriodForPulse(uint32_t pulseIndex, uint32_t stepCount);

void jogZForDiagnostic(bool dirHigh) {
  if (zAxisLocked) {
    Serial.println("Tu choi jog Z: truc dang khoa trong che do 2D.");
    return;
  }
  if (!zHomed) {
    Serial.println("Tu choi jog Z: can HOME Z truoc de ap dung gioi han hanh trinh.");
    return;
  }
  if (!zPositionWithinSoftLimits()) {
    zHomed = false;
    Serial.println("Tu choi jog Z: vi tri uoc tinh ngoai gioi han; HOME Z lai.");
    return;
  }

  const bool positiveAngle = dirHigh != (Z_HOME_DIR_LEVEL == HIGH);
  const uint32_t remainingSteps = positiveAngle
      ? Z_MAX_POSITION_STEPS - static_cast<uint32_t>(zPositionSteps)
      : static_cast<uint32_t>(zPositionSteps);
  if (remainingSteps == 0) {
    Serial.printf("Dung jog Z: da toi gioi han %s.\n",
                  positiveAngle ? "180 do" : "0 do");
    return;
  }
  const uint32_t stepCount = min(diagnosticJogSteps, remainingSteps);
  const bool homeActive = digitalRead(Z_HOME_PIN) == HIGH;
  if (homeActive &&
      zHomeDirectionKnown && dirHigh == zHomeDirHigh) {
    invalidateZPosition("jog Z");
    return;
  }
  if (homeActive && !zHomeDirectionKnown) {
    Serial.println("HOME Z dang ACTIVE, chua biet chieu back-off; hay nha cong tac truoc.");
    return;
  }

  digitalWrite(Z_STEPPER_DIR_PIN, dirHigh ? HIGH : LOW);
  enableStepper();
  delayMicroseconds(2);

  uint32_t pulsesCompleted = 0;
  for (uint32_t i = 0; i < stepCount; ++i) {
    if (digitalRead(Z_HOME_PIN) == HIGH) {
      if (!zHomeDirectionKnown) {
        zHomeDirectionKnown = true;
        zHomeDirHigh = dirHigh;
      }
      if (dirHigh == zHomeDirHigh) {
        digitalWrite(Z_STEPPER_STEP_PIN, LOW);
        invalidateZPosition("jog Z");
        return;
      }
    }

    const uint32_t halfPeriodUs =
        diagnosticHalfPeriodForPulse(i, stepCount);
    digitalWrite(Z_STEPPER_STEP_PIN, HIGH);
    delayMicroseconds(halfPeriodUs);
    const bool homeActivatedDuringPulse = digitalRead(Z_HOME_PIN) == HIGH;
    digitalWrite(Z_STEPPER_STEP_PIN, LOW);
    zPositionSteps += positiveAngle ? 1 : -1;
    zPositionDegrees =
        static_cast<float>(zPositionSteps) / Z_STEPS_PER_DEGREE;
    if (homeActivatedDuringPulse && !zHomeDirectionKnown) {
      zHomeDirectionKnown = true;
      zHomeDirHigh = dirHigh;
    }
    ++pulsesCompleted;
    if (homeActivatedDuringPulse && dirHigh == zHomeDirHigh) {
      invalidateZPosition("jog Z");
      return;
    }
    delayMicroseconds(halfPeriodUs);
  }

  Serial.printf("Jog Z %lu xung, DIR=%s; vi tri uoc tinh %.1f do.\n",
                static_cast<unsigned long>(pulsesCompleted),
                dirHigh ? "HIGH" : "LOW", zPositionDegrees);
}

uint32_t diagnosticHalfPeriodForPulse(uint32_t pulseIndex, uint32_t stepCount) {
  const uint32_t rampLength = stepCount / 2;
  if (rampLength == 0) {
    return DIAGNOSTIC_START_HALF_PERIOD_US;
  }

  const uint32_t distanceFromEdge = pulseIndex < stepCount - pulseIndex - 1
                                  ? pulseIndex
                                  : stepCount - pulseIndex - 1;
  if (distanceFromEdge >= rampLength) {
    return DIAGNOSTIC_CRUISE_HALF_PERIOD_US;
  }

  const uint32_t periodRange = DIAGNOSTIC_START_HALF_PERIOD_US
                             - DIAGNOSTIC_CRUISE_HALF_PERIOD_US;
  return DIAGNOSTIC_START_HALF_PERIOD_US
       - (periodRange * distanceFromEdge) / rampLength;
}

uint32_t cartesianHalfPeriodForPulse(uint32_t pulseIndex,
                                    uint32_t stepCount) {
  const uint32_t rampLength = stepCount / 2;
  if (rampLength == 0) {
    return CARTESIAN_START_HALF_PERIOD_US;
  }

  const uint32_t distanceFromEdge = pulseIndex < stepCount - pulseIndex - 1
                                  ? pulseIndex
                                  : stepCount - pulseIndex - 1;
  if (distanceFromEdge >= rampLength) {
    return CARTESIAN_CRUISE_HALF_PERIOD_US;
  }

  const uint32_t periodRange = CARTESIAN_START_HALF_PERIOD_US
                             - CARTESIAN_CRUISE_HALF_PERIOD_US;
  return CARTESIAN_START_HALF_PERIOD_US
       - (periodRange * distanceFromEdge) / rampLength;
}

float clampUnit(float value) {
  if (value < -1.0f) {
    return -1.0f;
  }
  if (value > 1.0f) {
    return 1.0f;
  }
  return value;
}

float minimumPlanarSideRadiusMm() {
  const float xLength = ARM_X_LINK_LENGTH_MM;
  const float yLength = ARM_Y_LINK_LENGTH_MM;
  return sqrtf(xLength * xLength + yLength * yLength
               - 2.0f * xLength * yLength
                     * ARM_SHANKS_MIN_ANGLE_COS);
}

float maximumPlanarSideRadiusMm() {
  const float xLength = ARM_X_LINK_LENGTH_MM;
  const float yLength = ARM_Y_LINK_LENGTH_MM;
  return sqrtf(xLength * xLength + yLength * yLength
               - 2.0f * xLength * yLength
                     * ARM_SHANKS_MAX_ANGLE_COS);
}

bool isAllowedPlanarPose(const PlanarPose& pose) {
  return isfinite(pose.reachMm) && isfinite(pose.heightMm) &&
         isfinite(pose.sideRadiusMm) && pose.reachMm > 0.0f &&
         (pose.heightMm >= 0.0f ||
          pose.reachMm >= ARM_MIN_REACH_BELOW_AXIS_MM) &&
         pose.sideRadiusMm >= minimumPlanarSideRadiusMm() &&
         pose.sideRadiusMm <= maximumPlanarSideRadiusMm();
}

bool isAllowedJointAnglePair(float xAngleRad, float yAngleRad) {
  const float interiorAngleCosine = -cosf(xAngleRad - yAngleRad);
  return interiorAngleCosine <= ARM_SHANKS_MIN_ANGLE_COS &&
         interiorAngleCosine >= ARM_SHANKS_MAX_ANGLE_COS;
}

bool isClearOfFloor(const PlanarPose& pose) {
  const float xHeight = ARM_X_LINK_LENGTH_MM * cosf(pose.xLinkAngleRad);
  const float yCosine = cosf(pose.yLinkAngleRad);
  const float bHeight = -ARM_PARALLELOGRAM_SHORT_SIDE_MM * yCosine;
  const float cHeight = xHeight + bHeight;
  const float wristHeight =
      xHeight + ARM_Y_LINK_LENGTH_MM * yCosine;
  const float floorHeight = -ARM_PIVOT_HEIGHT_FROM_FLOOR_MM;

  // The linkage stays above the floor; the modeled end-effector may touch it.
  return xHeight > floorHeight && bHeight > floorHeight &&
         cHeight > floorHeight && wristHeight >= floorHeight &&
         pose.heightMm >= floorHeight;
}

bool calculatePlanarInverse(float reachMm, float heightMm, PlanarPose& pose) {
  if (!isfinite(reachMm) || !isfinite(heightMm) || reachMm <= 0.0f) {
    return false;
  }

  const float radialFromShoulder = reachMm - ARM_END_EFFECTOR_OFFSET_MM;
  const float sideRadius = hypotf(radialFromShoulder, heightMm);
  if (sideRadius <= 0.0f) {
    return false;
  }

  const float xLength = ARM_X_LINK_LENGTH_MM;
  const float yLength = ARM_Y_LINK_LENGTH_MM;
  const float xAngleCosine =
      (xLength * xLength + sideRadius * sideRadius
       - yLength * yLength) /
      (2.0f * xLength * sideRadius);
  const float yAngleCosine =
      (yLength * yLength + sideRadius * sideRadius
       - xLength * xLength) /
      (2.0f * yLength * sideRadius);

  pose.reachMm = reachMm;
  pose.heightMm = heightMm;
  pose.sideRadiusMm = sideRadius;
  if (!isAllowedPlanarPose(pose) || xAngleCosine < -1.0001f ||
      xAngleCosine > 1.0001f || yAngleCosine < -1.0001f ||
      yAngleCosine > 1.0001f) {
    return false;
  }

  const float directionFromVertical = atan2f(radialFromShoulder, heightMm);
  pose.xLinkAngleRad =
      directionFromVertical - acosf(clampUnit(xAngleCosine));
  pose.yLinkAngleRad =
      directionFromVertical + acosf(clampUnit(yAngleCosine));
  return isfinite(pose.xLinkAngleRad) && isfinite(pose.yLinkAngleRad) &&
         isAllowedJointAnglePair(pose.xLinkAngleRad, pose.yLinkAngleRad) &&
         isClearOfFloor(pose);
}

bool calculatePlanarForward(uint32_t xSteps, uint32_t ySteps,
                            PlanarPose& pose) {
  const float radiansPerDegree = PI / 180.0f;
  const float stepsPerRadian = ARM_JOINT_STEPS_PER_DEGREE / radiansPerDegree;
  const float xHomeAngle =
      (ARM_X_HOME_ANGLE_FROM_VERTICAL_DEGREES +
       ARM_X_CALIBRATION_OFFSET_DEGREES) * radiansPerDegree;
  const float yHomeAngle =
      ARM_Y_HOME_ANGLE_FROM_VERTICAL_DEGREES * radiansPerDegree;
  const float xAngle =
      xHomeAngle + static_cast<float>(xSteps) / stepsPerRadian;
  const float yAngle =
      yHomeAngle + static_cast<float>(ySteps) / stepsPerRadian;
  // AD and DE use the same vertical-angle convention. AB points opposite DE.
  const float radialFromShoulder =
      ARM_X_LINK_LENGTH_MM * sinf(xAngle) +
      ARM_Y_LINK_LENGTH_MM * sinf(yAngle);
  const float height =
      ARM_X_LINK_LENGTH_MM * cosf(xAngle) +
      ARM_Y_LINK_LENGTH_MM * cosf(yAngle);

  pose.reachMm = radialFromShoulder + ARM_END_EFFECTOR_OFFSET_MM;
  pose.heightMm = height;
  pose.sideRadiusMm = hypotf(radialFromShoulder, height);
  pose.xLinkAngleRad = xAngle;
  pose.yLinkAngleRad = yAngle;
  return isAllowedPlanarPose(pose) &&
         isAllowedJointAnglePair(xAngle, yAngle) &&
         isClearOfFloor(pose);
}

bool calculatePlanarTargetSteps(float reachMm, float heightMm,
                                uint32_t& targetXSteps,
                                uint32_t& targetYSteps,
                                PlanarPose& targetPose) {
  if (!calculatePlanarInverse(reachMm, heightMm, targetPose)) {
    Serial.println("Tu choi: toa do vuot gioi han khop, tam voi hoac mat san.");
    return false;
  }

  const float radiansPerDegree = PI / 180.0f;
  const float targetX =
      (targetPose.xLinkAngleRad -
       (ARM_X_HOME_ANGLE_FROM_VERTICAL_DEGREES +
        ARM_X_CALIBRATION_OFFSET_DEGREES) * radiansPerDegree) *
      ARM_JOINT_STEPS_PER_DEGREE / radiansPerDegree;
  const float targetY =
      (targetPose.yLinkAngleRad -
       ARM_Y_HOME_ANGLE_FROM_VERTICAL_DEGREES * radiansPerDegree) *
      ARM_JOINT_STEPS_PER_DEGREE / radiansPerDegree;
  if (!isfinite(targetX) || !isfinite(targetY) || targetX < 0.0f ||
      targetY < 0.0f ||
      targetX > static_cast<float>(UINT32_MAX) ||
      targetY > static_cast<float>(UINT32_MAX)) {
    Serial.println("Tu choi: muc tieu khong the bieu dien tu moc HOME.");
    return false;
  }

  targetXSteps = static_cast<uint32_t>(lroundf(targetX));
  targetYSteps = static_cast<uint32_t>(lroundf(targetY));
  return true;
}

void jogXForDiagnostic(bool towardHome) {
  Serial.printf("Nhan lenh %s\n", towardHome ? "D" : "A");
  if (towardHome && digitalRead(X_HOME_PIN) == HIGH) {
    Serial.println("HOME X dang ACTIVE; D bi chan, dung A de back-off.");
    if (xHomed) {
      xPositionFromHomeSteps = 0;
    }
    return;
  }

  if (!xHomed || !yHomed) {
    Serial.println("Tu choi jog X: HOME ca X va Y truoc de kiem tra goc 35-145 do.");
    return;
  }

  PlanarPose currentPose;
  if (!calculatePlanarForward(xPositionFromHomeSteps,
                              yPositionFromHomeSteps, currentPose)) {
    Serial.println("Tu choi jog X: vi tri hien tai vuot goc hoac mat san.");
    return;
  }

  const uint32_t stepCount = towardHome && xHomed &&
                                     diagnosticJogSteps > xPositionFromHomeSteps
                                 ? xPositionFromHomeSteps
                                 : diagnosticJogSteps;
  if (stepCount == 0) {
    if (towardHome && xHomed && digitalRead(X_HOME_PIN) == LOW) {
      xHomed = false;
      Serial.println("X uoc tinh o goc nhung cong tac chua active; can HOME lai.");
    } else {
      Serial.println("X da o moc home; D khong phat them xung.");
    }
    return;
  }

  digitalWrite(STEPPER_DIR_PIN, towardHome ? HIGH : LOW);
  enableStepper();
  delayMicroseconds(2);

  uint32_t pulsesCompleted = 0;
  for (uint32_t i = 0; i < stepCount; ++i) {
    if (towardHome && digitalRead(X_HOME_PIN) == HIGH) {
      digitalWrite(STEPPER_STEP_PIN, LOW);
      Serial.println("HOME X ACTIVE; da dung chieu D.");
      if (xHomed) {
        xPositionFromHomeSteps = 0;
      }
      return;
    }

    const uint32_t nextXSteps = towardHome
        ? xPositionFromHomeSteps - pulsesCompleted - 1
        : xPositionFromHomeSteps + pulsesCompleted + 1;
    PlanarPose nextPose;
    if (!calculatePlanarForward(nextXSteps, yPositionFromHomeSteps,
                                nextPose)) {
      digitalWrite(STEPPER_STEP_PIN, LOW);
      Serial.println("Jog X dung: buoc tiep theo vuot goc hoac mat san.");
      break;
    }

    const uint32_t halfPeriodUs =
        diagnosticHalfPeriodForPulse(i, stepCount);
    digitalWrite(STEPPER_STEP_PIN, HIGH);
    delayMicroseconds(halfPeriodUs);
    digitalWrite(STEPPER_STEP_PIN, LOW);
    delayMicroseconds(halfPeriodUs);
    ++pulsesCompleted;
  }

  if (towardHome && digitalRead(X_HOME_PIN) == HIGH) {
    if (xHomed) {
      xPositionFromHomeSteps = 0;
    }
    Serial.println("HOME X ACTIVE; da dung chieu D.");
    return;
  }

  if (xHomed) {
    if (towardHome) {
      xPositionFromHomeSteps -= pulsesCompleted;
    } else {
      xPositionFromHomeSteps += pulsesCompleted;
    }
    if (towardHome && xPositionFromHomeSteps == 0) {
      xHomed = false;
      Serial.println("Khong gap cong tac tai goc uoc tinh; can HOME lai.");
      return;
    }
  }

  Serial.printf("Nhan lenh %s; jog X %lu xung, DIR=%s\n",
                towardHome ? "D" : "A",
                static_cast<unsigned long>(pulsesCompleted),
                towardHome ? "HIGH (home)" : "LOW (back-off)");
  if (xHomed) {
    Serial.printf("Vi tri X uoc tinh: %lu xung tu home\n",
                  static_cast<unsigned long>(xPositionFromHomeSteps));
  }
}

void jogYForDiagnostic(bool dirHigh) {
  const bool towardHome = dirHigh == (Y_HOME_DIR_LEVEL == HIGH);
  Serial.printf("Nhan lenh %s\n", dirHigh ? "I" : "K");
  if (towardHome && digitalRead(Y_HOME_PIN) == HIGH) {
    Serial.println("HOME Y dang ACTIVE; K bi chan, dung I de back-off.");
    if (yHomed) {
      yPositionFromHomeSteps = 0;
    }
    return;
  }

  if (!xHomed || !yHomed) {
    Serial.println("Tu choi jog Y: HOME ca X va Y truoc de kiem tra goc 35-145 do.");
    return;
  }

  PlanarPose currentPose;
  if (!calculatePlanarForward(xPositionFromHomeSteps,
                              yPositionFromHomeSteps, currentPose)) {
    Serial.println("Tu choi jog Y: vi tri hien tai vuot goc hoac mat san.");
    return;
  }

  const uint32_t stepCount = towardHome && yHomed &&
                                     INITIAL_DIAGNOSTIC_JOG_STEPS >
                                         yPositionFromHomeSteps
                                 ? yPositionFromHomeSteps
                                 : INITIAL_DIAGNOSTIC_JOG_STEPS;
  if (stepCount == 0) {
    if (towardHome && yHomed && digitalRead(Y_HOME_PIN) == LOW) {
      yHomed = false;
      Serial.println("Y uoc tinh o goc nhung cong tac chua active; can HOME lai.");
    } else {
      Serial.println("Y da o moc home; K khong phat them xung.");
    }
    return;
  }

  digitalWrite(Y_STEPPER_DIR_PIN, dirHigh ? HIGH : LOW);
  enableStepper();
  delayMicroseconds(2);

  uint32_t pulsesCompleted = 0;
  for (uint32_t i = 0; i < stepCount; ++i) {
    if (towardHome && digitalRead(Y_HOME_PIN) == HIGH) {
      digitalWrite(Y_STEPPER_STEP_PIN, LOW);
      Serial.println("HOME Y ACTIVE; da dung chieu K.");
      if (yHomed) {
        yPositionFromHomeSteps = 0;
      }
      return;
    }

    const uint32_t nextYSteps = towardHome
        ? yPositionFromHomeSteps - pulsesCompleted - 1
        : yPositionFromHomeSteps + pulsesCompleted + 1;
    PlanarPose nextPose;
    if (!calculatePlanarForward(xPositionFromHomeSteps, nextYSteps,
                                nextPose)) {
      digitalWrite(Y_STEPPER_STEP_PIN, LOW);
      Serial.println("Jog Y dung: buoc tiep theo vuot goc hoac mat san.");
      break;
    }

    const uint32_t halfPeriodUs =
        diagnosticHalfPeriodForPulse(i, stepCount);
    digitalWrite(Y_STEPPER_STEP_PIN, HIGH);
    delayMicroseconds(halfPeriodUs);
    digitalWrite(Y_STEPPER_STEP_PIN, LOW);
    delayMicroseconds(halfPeriodUs);
    ++pulsesCompleted;
  }

  if (towardHome && digitalRead(Y_HOME_PIN) == HIGH) {
    Serial.println("HOME Y ACTIVE; da dung chieu K.");
    if (yHomed) {
      yPositionFromHomeSteps = 0;
    }
    return;
  }

  if (yHomed) {
    if (towardHome) {
      yPositionFromHomeSteps -= pulsesCompleted;
    } else {
      yPositionFromHomeSteps += pulsesCompleted;
    }
    if (towardHome && yPositionFromHomeSteps == 0) {
      yHomed = false;
      Serial.println("Khong gap cong tac Y tai goc uoc tinh; can HOME lai.");
      return;
    }
  }

  Serial.printf("Nhan lenh %s; jog Y %lu xung, DIR=%s\n",
                dirHigh ? "I" : "K",
                static_cast<unsigned long>(pulsesCompleted),
                dirHigh ? "HIGH" : "LOW");
  if (yHomed) {
    Serial.printf("Vi tri Y uoc tinh: %lu xung tu home\n",
                  static_cast<unsigned long>(yPositionFromHomeSteps));
  }
}

bool pollCartesianAbort() {
  while (Serial.available()) {
    char key = static_cast<char>(Serial.read());
    if (key >= 'a' && key <= 'z') {
      key = static_cast<char>(key - ('a' - 'A'));
    }
    if (key == 'Q') {
      return true;
    }
  }
  return false;
}

bool movePlanarJointsTo(uint32_t targetXSteps, uint32_t targetYSteps) {
  const int32_t xDelta = static_cast<int32_t>(targetXSteps) -
                         static_cast<int32_t>(xPositionFromHomeSteps);
  const int32_t yDelta = static_cast<int32_t>(targetYSteps) -
                         static_cast<int32_t>(yPositionFromHomeSteps);
  const uint32_t xSteps = static_cast<uint32_t>(abs(xDelta));
  const uint32_t ySteps = static_cast<uint32_t>(abs(yDelta));
  const uint32_t totalSteps = xSteps > ySteps ? xSteps : ySteps;
  if (totalSteps == 0) {
    Serial.println("Da o tai muc tieu Cartesian.");
    return true;
  }

  const uint8_t xAwayDirLevel =
      X_HOME_DIR_LEVEL == HIGH ? LOW : HIGH;
  const uint8_t yAwayDirLevel =
      Y_HOME_DIR_LEVEL == HIGH ? LOW : HIGH;
  if (xDelta != 0) {
    digitalWrite(STEPPER_DIR_PIN,
                 xDelta > 0 ? xAwayDirLevel : X_HOME_DIR_LEVEL);
  }
  if (yDelta != 0) {
    digitalWrite(Y_STEPPER_DIR_PIN,
                 yDelta > 0 ? yAwayDirLevel : Y_HOME_DIR_LEVEL);
  }
  enableStepper();
  delayMicroseconds(2);

  uint32_t xAccumulator = 0;
  uint32_t yAccumulator = 0;
  for (uint32_t pulseIndex = 0; pulseIndex < totalSteps; ++pulseIndex) {
    if (pollCartesianAbort()) {
      Serial.println("Da huy chuyen dong Cartesian boi Q.");
      return false;
    }

    xAccumulator += xSteps;
    const bool stepX = xAccumulator >= totalSteps;
    if (stepX) {
      xAccumulator -= totalSteps;
    }
    yAccumulator += ySteps;
    const bool stepY = yAccumulator >= totalSteps;
    if (stepY) {
      yAccumulator -= totalSteps;
    }

    if (stepX && xDelta < 0 && digitalRead(X_HOME_PIN) == HIGH) {
      xPositionFromHomeSteps = 0;
      Serial.println("HOME X ACTIVE; dung chuyen dong Cartesian.");
      return false;
    }
    if (stepY && yDelta < 0 && digitalRead(Y_HOME_PIN) == HIGH) {
      yPositionFromHomeSteps = 0;
      Serial.println("HOME Y ACTIVE; dung chuyen dong Cartesian.");
      return false;
    }

    const uint32_t nextXSteps = static_cast<uint32_t>(
        static_cast<int32_t>(xPositionFromHomeSteps) +
        (stepX ? (xDelta > 0 ? 1 : -1) : 0));
    const uint32_t nextYSteps = static_cast<uint32_t>(
        static_cast<int32_t>(yPositionFromHomeSteps) +
        (stepY ? (yDelta > 0 ? 1 : -1) : 0));
    PlanarPose nextPose;
    if (!calculatePlanarForward(nextXSteps, nextYSteps, nextPose)) {
      Serial.println("Dung Cartesian: buoc tiep theo vuot goc hoac mat san.");
      return false;
    }

    const uint32_t halfPeriodUs =
        cartesianHalfPeriodForPulse(pulseIndex, totalSteps);
    if (stepX) {
      digitalWrite(STEPPER_STEP_PIN, HIGH);
    }
    if (stepY) {
      digitalWrite(Y_STEPPER_STEP_PIN, HIGH);
    }
    delayMicroseconds(halfPeriodUs);
    if (stepX) {
      digitalWrite(STEPPER_STEP_PIN, LOW);
    }
    if (stepY) {
      digitalWrite(Y_STEPPER_STEP_PIN, LOW);
    }
    delayMicroseconds(halfPeriodUs);

    xPositionFromHomeSteps = nextXSteps;
    yPositionFromHomeSteps = nextYSteps;

    if (stepX && xDelta < 0 && digitalRead(X_HOME_PIN) == HIGH) {
      xPositionFromHomeSteps = 0;
      Serial.println("HOME X ACTIVE; dung chuyen dong Cartesian.");
      return false;
    }
    if (stepY && yDelta < 0 && digitalRead(Y_HOME_PIN) == HIGH) {
      yPositionFromHomeSteps = 0;
      Serial.println("HOME Y ACTIVE; dung chuyen dong Cartesian.");
      return false;
    }
  }
  return true;
}

bool calculateSpatialTargetSteps(float worldXmm, float worldYmm,
                                 float worldZmm, uint32_t& targetXSteps,
                                 uint32_t& targetYSteps,
                                 int32_t& targetZSteps, float& targetYawDegrees,
                                 PlanarPose& targetPose) {
  if (!isfinite(worldXmm) || !isfinite(worldYmm) || !isfinite(worldZmm)) {
    Serial.println("Tu choi 3D: toa do phai la so huu han.");
    return false;
  }

  const float reachMm = hypotf(worldXmm, worldYmm);
  targetYawDegrees = atan2f(worldYmm, worldXmm) * 180.0f / PI;
  if (targetYawDegrees < Z_MIN_POSITION_DEGREES ||
      targetYawDegrees > Z_MAX_POSITION_DEGREES) {
    Serial.println("Tu choi 3D: yaw phai nam trong goc Z 0-180 do.");
    return false;
  }
  if (!calculatePlanarTargetSteps(reachMm, worldZmm, targetXSteps,
                                  targetYSteps, targetPose)) {
    return false;
  }

  targetZSteps = static_cast<int32_t>(
      lroundf(targetYawDegrees * Z_STEPS_PER_DEGREE));
  return targetZSteps >= 0 &&
         targetZSteps <= static_cast<int32_t>(Z_MAX_POSITION_STEPS);
}

bool moveSpatialJointsTo(uint32_t targetXSteps, uint32_t targetYSteps,
                         int32_t targetZSteps) {
  if (!zPositionWithinSoftLimits()) {
    zHomed = false;
    Serial.println("Tu choi 3D: bo dem vi tri Z vuot gioi han; HOME Z lai.");
    return false;
  }
  if (targetZSteps < 0 ||
      targetZSteps > static_cast<int32_t>(Z_MAX_POSITION_STEPS)) {
    Serial.println("Tu choi 3D: goc Z muc tieu vuot gioi han 0-180 do.");
    return false;
  }

  const int32_t xDelta = static_cast<int32_t>(targetXSteps) -
                         static_cast<int32_t>(xPositionFromHomeSteps);
  const int32_t yDelta = static_cast<int32_t>(targetYSteps) -
                         static_cast<int32_t>(yPositionFromHomeSteps);
  const int32_t zDelta = targetZSteps - zPositionSteps;
  const uint32_t xSteps = static_cast<uint32_t>(abs(xDelta));
  const uint32_t ySteps = static_cast<uint32_t>(abs(yDelta));
  const uint32_t zSteps = static_cast<uint32_t>(abs(zDelta));
  const uint32_t totalSteps =
      max(xSteps, max(ySteps, zSteps));
  if (totalSteps == 0) {
    return true;
  }

  const uint8_t xAwayDirLevel = X_HOME_DIR_LEVEL == HIGH ? LOW : HIGH;
  const uint8_t yAwayDirLevel = Y_HOME_DIR_LEVEL == HIGH ? LOW : HIGH;
  const uint8_t zAwayDirLevel = Z_HOME_DIR_LEVEL == HIGH ? LOW : HIGH;
  if (xDelta != 0) {
    digitalWrite(STEPPER_DIR_PIN,
                 xDelta > 0 ? xAwayDirLevel : X_HOME_DIR_LEVEL);
  }
  if (yDelta != 0) {
    digitalWrite(Y_STEPPER_DIR_PIN,
                 yDelta > 0 ? yAwayDirLevel : Y_HOME_DIR_LEVEL);
  }
  if (zDelta != 0) {
    digitalWrite(Z_STEPPER_DIR_PIN,
                 zDelta > 0 ? zAwayDirLevel : Z_HOME_DIR_LEVEL);
  }
  enableStepper();
  delayMicroseconds(2);

  uint32_t xAccumulator = 0;
  uint32_t yAccumulator = 0;
  uint32_t zAccumulator = 0;
  for (uint32_t pulseIndex = 0; pulseIndex < totalSteps; ++pulseIndex) {
    if (pollCartesianAbort()) {
      Serial.println("Da huy chuyen dong 3D boi Q.");
      return false;
    }

    xAccumulator += xSteps;
    const bool stepX = xAccumulator >= totalSteps;
    if (stepX) xAccumulator -= totalSteps;
    yAccumulator += ySteps;
    const bool stepY = yAccumulator >= totalSteps;
    if (stepY) yAccumulator -= totalSteps;
    zAccumulator += zSteps;
    const bool stepZ = zAccumulator >= totalSteps;
    if (stepZ) zAccumulator -= totalSteps;

    if (stepX && xDelta < 0 && digitalRead(X_HOME_PIN) == HIGH) {
      xPositionFromHomeSteps = 0;
      Serial.println("HOME X ACTIVE; dung chuyen dong 3D.");
      return false;
    }
    if (stepY && yDelta < 0 && digitalRead(Y_HOME_PIN) == HIGH) {
      yPositionFromHomeSteps = 0;
      Serial.println("HOME Y ACTIVE; dung chuyen dong 3D.");
      return false;
    }
    if (stepZ && zDelta < 0 && digitalRead(Z_HOME_PIN) == HIGH) {
      invalidateZPosition("3D");
      return false;
    }

    const int32_t nextXSigned =
        static_cast<int32_t>(xPositionFromHomeSteps) +
        (stepX ? (xDelta > 0 ? 1 : -1) : 0);
    const int32_t nextYSigned =
        static_cast<int32_t>(yPositionFromHomeSteps) +
        (stepY ? (yDelta > 0 ? 1 : -1) : 0);
    const int32_t nextZSteps =
        zPositionSteps + (stepZ ? (zDelta > 0 ? 1 : -1) : 0);
    if (nextXSigned < 0 || nextYSigned < 0 || nextZSteps < 0 ||
        nextZSteps > static_cast<int32_t>(Z_MAX_POSITION_STEPS)) {
      Serial.println("Dung 3D: buoc tiep theo vuot gioi han hanh trinh.");
      return false;
    }

    PlanarPose nextPose;
    if (!calculatePlanarForward(static_cast<uint32_t>(nextXSigned),
                                static_cast<uint32_t>(nextYSigned),
                                nextPose)) {
      Serial.println("Dung 3D: buoc tiep theo vuot vung an toan X/Y.");
      return false;
    }

    const uint32_t halfPeriodUs =
        cartesianHalfPeriodForPulse(pulseIndex, totalSteps);
    if (stepX) digitalWrite(STEPPER_STEP_PIN, HIGH);
    if (stepY) digitalWrite(Y_STEPPER_STEP_PIN, HIGH);
    if (stepZ) digitalWrite(Z_STEPPER_STEP_PIN, HIGH);
    delayMicroseconds(halfPeriodUs);
    if (stepX) digitalWrite(STEPPER_STEP_PIN, LOW);
    if (stepY) digitalWrite(Y_STEPPER_STEP_PIN, LOW);
    if (stepZ) digitalWrite(Z_STEPPER_STEP_PIN, LOW);
    delayMicroseconds(halfPeriodUs);

    xPositionFromHomeSteps = static_cast<uint32_t>(nextXSigned);
    yPositionFromHomeSteps = static_cast<uint32_t>(nextYSigned);
    zPositionSteps = nextZSteps;
    zPositionDegrees =
        static_cast<float>(zPositionSteps) / Z_STEPS_PER_DEGREE;

    if (stepX && xDelta < 0 && digitalRead(X_HOME_PIN) == HIGH) {
      xPositionFromHomeSteps = 0;
      Serial.println("HOME X ACTIVE; dung chuyen dong 3D.");
      return false;
    }
    if (stepY && yDelta < 0 && digitalRead(Y_HOME_PIN) == HIGH) {
      yPositionFromHomeSteps = 0;
      Serial.println("HOME Y ACTIVE; dung chuyen dong 3D.");
      return false;
    }
    if (stepZ && zDelta < 0 && digitalRead(Z_HOME_PIN) == HIGH) {
      invalidateZPosition("3D");
      return false;
    }
  }
  return true;
}

void moveToSpatialCartesian(float worldXmm, float worldYmm, float worldZmm) {
  if (zAxisLocked) {
    Serial.println("Tu choi 3D: hay chuyen sang che do 3D de mo khoa Z.");
    return;
  }
  if (!xHomed || !yHomed || !zHomed) {
    Serial.println("Tu choi 3D: can HOME ca X, Y va Z truoc.");
    return;
  }

  PlanarPose currentPose;
  if (!calculatePlanarForward(xPositionFromHomeSteps,
                              yPositionFromHomeSteps, currentPose)) {
    Serial.println("Tu choi 3D: vi tri X/Y hien tai vuot vung an toan.");
    return;
  }

  const float currentYawDegrees = zPositionDegrees;
  const float currentYawRadians = currentYawDegrees * PI / 180.0f;
  const float currentXmm = currentPose.reachMm * cosf(currentYawRadians);
  const float currentYmm = currentPose.reachMm * sinf(currentYawRadians);
  const float deltaX = worldXmm - currentXmm;
  const float deltaY = worldYmm - currentYmm;
  const float deltaZ = worldZmm - currentPose.heightMm;
  const float distanceMm =
      sqrtf(deltaX * deltaX + deltaY * deltaY + deltaZ * deltaZ);
  const float maximumPossiblePathMm =
      2.0f * (ARM_X_LINK_LENGTH_MM + ARM_Y_LINK_LENGTH_MM +
              ARM_END_EFFECTOR_OFFSET_MM);
  if (!isfinite(distanceMm) || distanceMm > maximumPossiblePathMm) {
    Serial.println("Tu choi 3D: do dai duong di vuot tam voi co cau.");
    return;
  }
  const uint32_t segmentCount = static_cast<uint32_t>(
      ceilf(distanceMm / ARM_SPATIAL_PATH_SAMPLE_MM));

  uint32_t targetXSteps = 0;
  uint32_t targetYSteps = 0;
  int32_t targetZSteps = 0;
  float targetYawDegrees = 0.0f;
  PlanarPose targetPose;
  for (uint32_t segment = 1; segment <= segmentCount; ++segment) {
    const float fraction = static_cast<float>(segment) / segmentCount;
    if (!calculateSpatialTargetSteps(
            currentXmm + deltaX * fraction,
            currentYmm + deltaY * fraction,
            currentPose.heightMm + deltaZ * fraction,
            targetXSteps, targetYSteps, targetZSteps, targetYawDegrees,
            targetPose)) {
      Serial.println("Tu choi 3D: duong di cat ngoai vung an toan.");
      return;
    }
  }

  if (segmentCount == 0) {
    Serial.println("3D da o tai muc tieu.");
    return;
  }

  Serial.printf("3D muc tieu X=%.1f Y=%.1f Z=%.1f mm; yaw=%.1f do.\n",
                worldXmm, worldYmm, worldZmm, targetYawDegrees);
  Serial.println("Nhan Q de dung.");

  for (uint32_t segment = 1; segment <= segmentCount; ++segment) {
    const float fraction = static_cast<float>(segment) / segmentCount;
    if (!calculateSpatialTargetSteps(
            currentXmm + deltaX * fraction,
            currentYmm + deltaY * fraction,
            currentPose.heightMm + deltaZ * fraction,
            targetXSteps, targetYSteps, targetZSteps, targetYawDegrees,
            targetPose) ||
        !moveSpatialJointsTo(targetXSteps, targetYSteps, targetZSteps)) {
      return;
    }
  }

  const float yawRadians = zPositionDegrees * PI / 180.0f;
  const float finalXmm = targetPose.reachMm * cosf(yawRadians);
  const float finalYmm = targetPose.reachMm * sinf(yawRadians);
  Serial.printf("Cartesian 3D xong: X=%.1f Y=%.1f Z=%.1f mm; yaw=%.1f do.\n",
                finalXmm, finalYmm, targetPose.heightMm, zPositionDegrees);
}

void moveToPlanarCartesian(float reachMm, float heightMm) {
  if (!zAxisLocked) {
    Serial.println("Tu choi 2D: chuyen sang che do 2D de khoa Z truoc.");
    return;
  }
  if (!xHomed || !yHomed) {
    Serial.println("Tu choi: can HOME ca X va Y truoc khi dung P.");
    return;
  }

  PlanarPose currentPose;
  if (!calculatePlanarForward(xPositionFromHomeSteps,
                              yPositionFromHomeSteps, currentPose)) {
    Serial.println("Tu choi: vi tri X/Y hien tai vuot goc hoac mat san.");
    return;
  }

  uint32_t targetXSteps = 0;
  uint32_t targetYSteps = 0;
  PlanarPose targetPose;
  if (!calculatePlanarTargetSteps(reachMm, heightMm, targetXSteps,
                                  targetYSteps, targetPose)) {
    return;
  }

  Serial.printf("Cartesian muc tieu R=%.1f mm H=%.1f mm; "
                "X=%.2f deg Y=%.2f deg; xung tu home X=%lu Y=%lu.\n",
                reachMm, heightMm,
                targetPose.xLinkAngleRad * 180.0f / PI,
                targetPose.yLinkAngleRad * 180.0f / PI,
                static_cast<unsigned long>(targetXSteps),
                static_cast<unsigned long>(targetYSteps));
  Serial.println("Nhan Q de dung.");

  if (!movePlanarJointsTo(targetXSteps, targetYSteps)) {
    return;
  }

  PlanarPose finalPose;
  if (calculatePlanarForward(xPositionFromHomeSteps,
                             yPositionFromHomeSteps, finalPose)) {
    Serial.printf("Cartesian xong: R=%.1f mm H=%.1f mm; "
                  "X=%lu Y=%lu xung tu home.\n",
                  finalPose.reachMm, finalPose.heightMm,
                  static_cast<unsigned long>(xPositionFromHomeSteps),
                  static_cast<unsigned long>(yPositionFromHomeSteps));
  }
}

void moveStepper(long steps) {
  if (steps == 0) {
    return;
  }

  digitalWrite(STEPPER_DIR_PIN, steps > 0 ? HIGH : LOW);
  enableStepper();
  delayMicroseconds(2);

  const uint32_t stepCount = steps > 0
                           ? static_cast<uint32_t>(steps)
                           : static_cast<uint32_t>(-steps);

  for (uint32_t i = 0; i < stepCount; ++i) {
    digitalWrite(STEPPER_STEP_PIN, HIGH);
    delayMicroseconds(stepHalfPeriodUs);
    digitalWrite(STEPPER_STEP_PIN, LOW);
    delayMicroseconds(stepHalfPeriodUs);
  }

  Serial.printf("Da phat %lu xung\n",
                static_cast<unsigned long>(stepCount));
}

void finishCartesianCommand() {
  collectingCartesianCommand = false;
  if (cartesianCommandOverflow) {
    Serial.println("Tu choi P: dong lenh qua dai.");
    return;
  }

  cartesianCommandLine[cartesianCommandLength] = '\0';
  float reachMm = 0.0f;
  float heightMm = 0.0f;
  float worldZmm = 0.0f;
  char extraCharacter = '\0';
  const int valueCount = sscanf(cartesianCommandLine, "%f %f %f %c",
                                &reachMm, &heightMm, &worldZmm,
                                &extraCharacter);
  if (valueCount == 2) {
    moveToPlanarCartesian(reachMm, heightMm);
  } else if (valueCount == 3) {
    moveToSpatialCartesian(reachMm, heightMm, worldZmm);
  } else {
    Serial.println("Cu phap 2D: P <R_mm> <H_mm>; 3D: P <X_mm> <Y_mm> <Z_mm>.");
    return;
  }
}

void printControlMode() {
  Serial.printf("Che do dieu khien: %s\n",
                zAxisLocked ? "2D (Z KHOA)" : "3D (Z MO)");
}

void finishZCommand() {
  collectingZCommand = false;
  zCommandLine[zCommandLength] = '\0';
  float degrees = 0.0f;
  char extraCharacter = '\0';
  if (sscanf(zCommandLine, "%f %c", &degrees, &extraCharacter) != 1) {
    Serial.println("Cu phap: Z <goc>; vi du Z 45 hoac Z 180.");
    return;
  }
  moveZToDegrees(degrees);
}

void finishGripperCommand() {
  collectingGripperCommand = false;
  if (gripperCommandOverflow) {
    Serial.println("Tu choi servo: dong lenh qua dai.");
    return;
  }

  gripperCommandLine[gripperCommandLength] = '\0';
  float degrees = 0.0f;
  char extraCharacter = '\0';
  if (sscanf(gripperCommandLine, "%f %c", &degrees, &extraCharacter) != 1) {
    Serial.println("Cu phap: G <goc>; vi du G 90.");
    return;
  }
  setGripperServoAngle(degrees);
}

void printStepCommands() {
  Serial.printf("CHE DO KIEM TRA: X A/D va Z C/V jog %lu xung; + / - doi so xung\n",
                static_cast<unsigned long>(diagnosticJogSteps));
  Serial.println("D = DIR HIGH, huong home; bi chan khi HOME X active.");
  Serial.println("A = DIR LOW, lui khoi home; van duoc phep back-off khi cong tac active.");
  Serial.println("+ tang 5 xung (toi da 20); - giam 5 xung (toi thieu 5).");
  Serial.println("K = DIR LOW, huong home Y; I = DIR HIGH, back-off.");
  Serial.println("C/V = jog Z DIR LOW/HIGH; can HOME Z va bi chan tai 0-180 do.");
  Serial.println("Neu HOME Z tac dong, dung chieu ve cong tac; chieu doi dien de back-off.");
  Serial.printf("H = home X (toi da %lu xung); Y = home Y (toi da %lu xung); Q = huy.\n",
                static_cast<unsigned long>(X_HOME_MAX_SEEK_STEPS),
                static_cast<unsigned long>(Y_HOME_MAX_SEEK_STEPS));
  Serial.println("2 = che do 2D khoa Z; 3 = che do 3D mo Z.");
  Serial.println("Che do 2D: P <R_mm> <H_mm>; can HOME X/Y.");
  Serial.println("Che do 3D: P <X_mm> <Y_mm> <Z_mm>; can HOME ca X/Y/Z.");
  Serial.println("Trong 3D, Z toa do la chieu cao tu truc A; Z dong co la yaw 0-180 do.");
  Serial.printf("T = home Z (DIR %s); Z <goc> = dat truc Z trong khoang 0 den 180 do.\n",
                Z_HOME_DIR_LEVEL == HIGH ? "HIGH" : "LOW");
  Serial.println("G <goc> = dat servo kep MG90S trong khoang 5 den 100 do.");
  Serial.println("R/L/W/S/E/X dang bi khoa. Bam ? de xem trang thai.");
}

void handleSerialCommand() {
  while (Serial.available()) {
    char key = static_cast<char>(Serial.read());

    if (collectingZCommand) {
      if (key == '\r' || key == '\n') {
        if (zCommandLength > 0) {
          finishZCommand();
        } else {
          collectingZCommand = false;
        }
      } else if (key == 'Q' || key == 'q') {
        collectingZCommand = false;
        Serial.println("Da huy nhap lenh Z.");
      } else if (zCommandLength < sizeof(zCommandLine) - 1) {
        zCommandLine[zCommandLength++] = key;
      }
      continue;
    }

    if (collectingGripperCommand) {
      if (key == '\r' || key == '\n') {
        if (gripperCommandLength > 0 || gripperCommandOverflow) {
          finishGripperCommand();
        } else {
          collectingGripperCommand = false;
        }
      } else if (key == 'Q' || key == 'q') {
        collectingGripperCommand = false;
        Serial.println("Da huy nhap lenh servo.");
      } else if (gripperCommandLength < sizeof(gripperCommandLine) - 1) {
        gripperCommandLine[gripperCommandLength++] = key;
      } else {
        gripperCommandOverflow = true;
      }
      continue;
    }

    if (collectingCartesianCommand) {
      if (key == '\r' || key == '\n') {
        if (cartesianCommandLength > 0 || cartesianCommandOverflow) {
          finishCartesianCommand();
        } else {
          collectingCartesianCommand = false;
        }
      } else if (key == 'Q' || key == 'q') {
        if (cartesianCommandLength == 0) {
          collectingCartesianCommand = false;
          Serial.println("Da huy nhap lenh P.");
        } else if (cartesianCommandLength <
                   sizeof(cartesianCommandLine) - 1) {
          cartesianCommandLine[cartesianCommandLength++] = key;
        }
      } else if (cartesianCommandLength <
                 sizeof(cartesianCommandLine) - 1) {
        cartesianCommandLine[cartesianCommandLength++] = key;
      } else {
        cartesianCommandOverflow = true;
      }
      continue;
    }

    if (key >= 'a' && key <= 'z') {
      key = static_cast<char>(key - ('a' - 'A'));
    }

    if (motorCommandsLocked) {
      switch (key) {
        case 'A':
          jogXForDiagnostic(false);
          break;
        case 'D':
          jogXForDiagnostic(true);
          break;
        case 'I':
          jogYForDiagnostic(true);
          break;
        case 'K':
          jogYForDiagnostic(false);
          break;
        case 'C':
          jogZForDiagnostic(false);
          break;
        case 'V':
          jogZForDiagnostic(true);
          break;
        case '+':
          if (diagnosticJogSteps < MAX_DIAGNOSTIC_JOG_STEPS) {
            diagnosticJogSteps += DIAGNOSTIC_JOG_STEP_INCREMENT;
          }
          Serial.printf("Jog X/Z moi lenh: %lu xung\n",
                        static_cast<unsigned long>(diagnosticJogSteps));
          break;
        case '-':
          if (diagnosticJogSteps > INITIAL_DIAGNOSTIC_JOG_STEPS) {
            diagnosticJogSteps -= DIAGNOSTIC_JOG_STEP_INCREMENT;
          }
          Serial.printf("Jog X/Z moi lenh: %lu xung\n",
                        static_cast<unsigned long>(diagnosticJogSteps));
          break;
        case 'H':
          homeX();
          break;
        case 'Y':
          homeY();
          break;
        case 'T':
          homeZ();
          break;
        case 'Z':
          collectingZCommand = true;
          zCommandLength = 0;
          Serial.println("Nhap goc Z (0 den 180), roi Enter.");
          break;
        case '2':
          setZAxisLocked(true);
          break;
        case '3':
          setZAxisLocked(false);
          break;
        case 'G':
          collectingGripperCommand = true;
          gripperCommandOverflow = false;
          gripperCommandLength = 0;
          Serial.println("Nhap goc servo kep (5 den 100), roi Enter.");
          break;
        case 'P':
          collectingCartesianCommand = true;
          cartesianCommandOverflow = false;
          cartesianCommandLength = 0;
          if (zAxisLocked) {
            Serial.println("Nhap R (tam voi ngang, mm) va H (do cao tu A, mm), roi Enter.");
            Serial.println("Bam Q de huy.");
          } else {
            Serial.println("Nhap X Y Z (mm; Z cao tu A), roi Enter.");
            Serial.println("Bam Q de huy.");
          }
          break;
        case '?':
          printStepCommands();
          for (const HomeSwitchState& homeSwitch : homeSwitches) {
            printHomeSwitchState(homeSwitch);
          }
          Serial.printf("Trang thai X: %s",
                        xHomed ? "DA HOME" : "CHUA HOME");
          if (xHomed) {
            Serial.printf(", %lu xung tu home",
                          static_cast<unsigned long>(xPositionFromHomeSteps));
          }
          Serial.println();
          Serial.printf("Trang thai Y: %s",
                        yHomed ? "DA HOME" : "CHUA HOME");
          if (yHomed) {
            Serial.printf(", %lu xung tu home",
                          static_cast<unsigned long>(yPositionFromHomeSteps));
          }
          Serial.println();
          printControlMode();
          if (xHomed && yHomed) {
            PlanarPose currentPose;
            if (calculatePlanarForward(xPositionFromHomeSteps,
                                       yPositionFromHomeSteps, currentPose)) {
              Serial.printf("Vi tri Cartesian uoc tinh: "
                            "R=%.1f mm H=%.1f mm; "
                            "goc X=%.2f deg Y=%.2f deg.\n",
                            currentPose.reachMm, currentPose.heightMm,
                            currentPose.xLinkAngleRad * 180.0f / PI,
                            currentPose.yLinkAngleRad * 180.0f / PI);
            } else {
              Serial.println("Vi tri X/Y uoc tinh dang vuot goc hoac mat san.");
            }
          }
          Serial.printf("Trang thai Z: %s",
                        zHomed ? "DA HOME" : "CHUA HOME");
          if (zHomed) {
            Serial.printf(", %.1f do, %ld xung tu home",
                          zPositionDegrees,
                          static_cast<long>(zPositionSteps));
          }
          Serial.printf("; chieu ve cong tac %s\n",
                        zHomeDirectionKnown
                            ? (zHomeDirHigh ? "DIR HIGH" : "DIR LOW")
                            : "chua xac dinh");
          if (gripperServoCommanded) {
            Serial.printf("Servo gripper: %.1f do\n", gripperServoDegrees);
          } else {
            Serial.println("Servo gripper: CHUA DAT GOC");
          }
          break;
        case '\r':
        case '\n':
          break;
        default:
          Serial.println("Lenh khong ho tro; bam ? de xem danh sach.");
          break;
      }
      continue;
    }

    switch (key) {
      case 'A':
        moveStepper(-static_cast<long>(JOG_STEPS_PER_KEY));
        break;
      case 'D':
        moveStepper(static_cast<long>(JOG_STEPS_PER_KEY));
        break;
      case 'W':
        if (stepHalfPeriodUs <= MIN_STEP_HALF_PERIOD_US) {
          Serial.println("Da dat gioi han toc do nhanh");
        } else {
          stepHalfPeriodUs -= SPEED_ADJUSTMENT_US;
          if (stepHalfPeriodUs < MIN_STEP_HALF_PERIOD_US) {
            stepHalfPeriodUs = MIN_STEP_HALF_PERIOD_US;
          }
          Serial.printf("Nua chu ky xung: %lu us\n",
                        static_cast<unsigned long>(stepHalfPeriodUs));
        }
        break;
      case 'S':
        if (stepHalfPeriodUs >= MAX_STEP_HALF_PERIOD_US) {
          Serial.println("Da dat gioi han toc do cham");
        } else {
          stepHalfPeriodUs += SPEED_ADJUSTMENT_US;
          if (stepHalfPeriodUs > MAX_STEP_HALF_PERIOD_US) {
            stepHalfPeriodUs = MAX_STEP_HALF_PERIOD_US;
          }
          Serial.printf("Nua chu ky xung: %lu us\n",
                        static_cast<unsigned long>(stepHalfPeriodUs));
        }
        break;
      case 'R':
        moveStepper(static_cast<long>(FULL_STEPS_PER_REVOLUTION));
        break;
      case 'L':
        moveStepper(-static_cast<long>(FULL_STEPS_PER_REVOLUTION));
        break;
      case 'E':
        enableStepper();
        Serial.println("Da bat driver");
        break;
      case 'X':
        disableStepper();
        Serial.println("Da tat driver");
        break;
      case '?':
        printStepCommands();
        break;
      case '\r':
      case '\n':
        break;
    }
  }
}
} // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  rgbLedWrite(RGB_PIN, 0, 0, 0);

  pinMode(STEPPER_STEP_PIN, OUTPUT);
  pinMode(STEPPER_DIR_PIN, OUTPUT);
  pinMode(Y_STEPPER_STEP_PIN, OUTPUT);
  pinMode(Y_STEPPER_DIR_PIN, OUTPUT);
  pinMode(Z_STEPPER_STEP_PIN, OUTPUT);
  pinMode(Z_STEPPER_DIR_PIN, OUTPUT);
  pinMode(STEPPER_ENABLE_PIN, OUTPUT);
  gripperServoReady = ledcAttach(
      GRIPPER_SERVO_PIN, GRIPPER_SERVO_PWM_FREQUENCY_HZ,
      GRIPPER_SERVO_PWM_RESOLUTION_BITS);
  if (!gripperServoReady) {
    Serial.println("Loi: khong the khoi tao PWM servo tren GPIO 14.");
  }
  digitalWrite(STEPPER_STEP_PIN, LOW);
  digitalWrite(STEPPER_DIR_PIN, LOW);
  digitalWrite(Y_STEPPER_STEP_PIN, LOW);
  digitalWrite(Y_STEPPER_DIR_PIN, LOW);
  digitalWrite(Z_STEPPER_STEP_PIN, LOW);
  digitalWrite(Z_STEPPER_DIR_PIN, LOW);
  disableStepper();
  setupHomeSwitches();

  previousRgbMillis = millis();
}

void loop() {
  const unsigned long currentMillis = millis();
  handleHomeSwitches(currentMillis);
  handleSerialCommand();

  if (currentMillis - previousRgbMillis >= RGB_LED_INTERVAL) {
    previousRgbMillis = currentMillis;
    rgbLedOn = !rgbLedOn;
    rgbLedWrite(RGB_PIN, rgbLedOn ? 255 : 0, 0, 0);
  }

}


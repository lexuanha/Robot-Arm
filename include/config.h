#pragma once

#define RGB_PIN 48

constexpr unsigned long SERIAL_BAUD_RATE = 115200;
constexpr unsigned long RGB_LED_INTERVAL = 500;

// CNC Shield stepper output for the X axis.
constexpr uint8_t STEPPER_STEP_PIN = 4;
constexpr uint8_t STEPPER_DIR_PIN = 5;
constexpr uint8_t STEPPER_ENABLE_PIN = 6;

constexpr uint8_t Y_STEPPER_STEP_PIN = 7;
constexpr uint8_t Y_STEPPER_DIR_PIN = 8;
constexpr uint8_t Z_STEPPER_STEP_PIN = 9;
constexpr uint8_t Z_STEPPER_DIR_PIN = 10;

constexpr uint8_t X_HOME_PIN = 11;
constexpr uint8_t Y_HOME_PIN = 12;
constexpr uint8_t Z_HOME_PIN = 13;
constexpr uint8_t X_HOME_DIR_LEVEL = HIGH;
constexpr uint8_t Y_HOME_DIR_LEVEL = LOW;
constexpr uint32_t HOME_SWITCH_DEBOUNCE_MS = 30;
constexpr uint32_t INITIAL_DIAGNOSTIC_JOG_STEPS = 100;
constexpr uint32_t DIAGNOSTIC_JOG_STEP_INCREMENT = 25;
constexpr uint32_t MAX_DIAGNOSTIC_JOG_STEPS = 500;
constexpr uint32_t DIAGNOSTIC_START_HALF_PERIOD_US = 1500;
constexpr uint32_t DIAGNOSTIC_CRUISE_HALF_PERIOD_US = 800;
constexpr uint32_t X_HOME_MAX_SEEK_STEPS = 4000;
constexpr uint32_t Y_HOME_MAX_SEEK_STEPS = 3200;
constexpr uint8_t Z_HOME_DIR_LEVEL = HIGH;
constexpr float Z_MIN_POSITION_DEGREES = 0.0f;
constexpr float Z_MAX_POSITION_DEGREES = 180.0f;
constexpr float Z_STEPS_PER_DEGREE = 40.0f;
constexpr float ARM_SPATIAL_PATH_SAMPLE_MM = 2.0f;
constexpr uint32_t Z_MAX_POSITION_STEPS =
    static_cast<uint32_t>(Z_MAX_POSITION_DEGREES * Z_STEPS_PER_DEGREE);
constexpr uint32_t Z_HOME_MAX_SEEK_STEPS = Z_MAX_POSITION_STEPS;
constexpr uint8_t GRIPPER_SERVO_PIN = 14;
constexpr uint32_t GRIPPER_SERVO_PWM_FREQUENCY_HZ = 50;
constexpr uint8_t GRIPPER_SERVO_PWM_RESOLUTION_BITS = 14;
constexpr uint32_t GRIPPER_SERVO_PWM_PERIOD_US = 1000000UL /
    GRIPPER_SERVO_PWM_FREQUENCY_HZ;
constexpr uint16_t GRIPPER_SERVO_MIN_PULSE_US = 500;
constexpr uint16_t GRIPPER_SERVO_MAX_PULSE_US = 2500;
constexpr float GRIPPER_SERVO_MIN_DEGREES = 5.0f;
constexpr float GRIPPER_SERVO_MAX_DEGREES = 100.0f;
constexpr float GRIPPER_SERVO_MOVE_STEP_DEGREES = 6.0f;
constexpr uint32_t GRIPPER_SERVO_MOVE_STEP_INTERVAL_MS = 20;
// Planar linkage: AD=BC=X link, AB=CD=short side, and DE=Y output link.
// In the side view AD=(sin X, cos X); AB points as (-sin Y, -cos Y), and
// DE points opposite AB.
constexpr float ARM_X_LINK_LENGTH_MM = 137.0f;
constexpr float ARM_Y_LINK_LENGTH_MM = 137.0f; // DE is parallel and opposite to AB.
constexpr float ARM_PARALLELOGRAM_SHORT_SIDE_MM = 36.0f;
constexpr float ARM_X_HOME_ANGLE_FROM_VERTICAL_DEGREES = -60.0f;
constexpr float ARM_Y_HOME_ANGLE_FROM_VERTICAL_DEGREES = 75.0f;
// Calibrated from HOME to vertical: 1800 pulses / 40 pulses per degree = 45 degrees.
// Effective X HOME angle is -60 + 15 = -45 degrees from vertical.
constexpr float ARM_X_CALIBRATION_OFFSET_DEGREES = 15.0f;
constexpr uint32_t HOME_BACKOFF_MAX_STEPS = 160;
constexpr uint32_t HOME_REAPPROACH_MAX_STEPS = 160;
constexpr uint32_t HOME_START_HALF_PERIOD_US = 1000;
constexpr uint32_t HOME_CRUISE_HALF_PERIOD_US = 500;
constexpr uint32_t HOME_ACCEL_RAMP_STEPS = 160;
constexpr uint32_t HOME_INPUT_TIMEOUT_MS = 250;

constexpr float ARM_END_EFFECTOR_OFFSET_MM = 42.0f;
constexpr float ARM_PIVOT_HEIGHT_FROM_FLOOR_MM = 110.0f;
constexpr float ARM_MIN_REACH_BELOW_AXIS_MM = 110.0f;
constexpr float ARM_PLANAR_PATH_GRID_SPACING_MM = 5.0f;
// Interior angle between X/Y links is constrained to 35..145 degrees.
constexpr float ARM_SHANKS_MIN_ANGLE_COS = 0.819152044f;  // cos(35 deg)
constexpr float ARM_SHANKS_MAX_ANGLE_COS = -0.819152044f; // cos(145 deg)
constexpr float ARM_JOINT_STEPS_PER_DEGREE =
    (200.0f * 16.0f * 90.0f) / (20.0f * 360.0f);
constexpr uint32_t CARTESIAN_START_HALF_PERIOD_US = 1000;
constexpr uint32_t CARTESIAN_CRUISE_HALF_PERIOD_US = 500;

// Default: 200 full steps per revolution, 800 us half-period.
constexpr uint32_t FULL_STEPS_PER_REVOLUTION = 200;
constexpr uint32_t DEFAULT_STEP_HALF_PERIOD_US = 800;
constexpr uint32_t JOG_STEPS_PER_KEY = 10;
constexpr uint32_t SPEED_ADJUSTMENT_US = 100;
constexpr uint32_t MIN_STEP_HALF_PERIOD_US = 100;
constexpr uint32_t MAX_STEP_HALF_PERIOD_US = 100000;

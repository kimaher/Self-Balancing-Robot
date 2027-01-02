// Tunable constants for the balance controller.
#pragma once

#include <stdint.h>

namespace config {

// ---- Loop timing ----
constexpr float LOOP_HZ = 200.0f;
constexpr float DT = 1.0f / LOOP_HZ;

// Speed (outer) loop runs every 4th tick (50 Hz), giving the angle loop time
// to settle and the encoders more counts per measurement.
constexpr uint32_t SPEED_LOOP_DIVIDER = 4;
constexpr float SPEED_LOOP_DT = DT * SPEED_LOOP_DIVIDER;

// ---- Tilt estimation ----
// Complementary filter, tau = DT * a / (1 - a) ~= 1 s. Leans heavily on the
// gyro because the accelerometer is corrupted whenever the robot accelerates.
constexpr float FILTER_ALPHA = 0.995f;
constexpr uint32_t GYRO_CAL_SAMPLES = 200;  // 1 s, robot must be still

// ---- Safety ----
constexpr float MAX_TILT_DEG = 40.0f;           // cut motors beyond this
constexpr float RESTART_TILT_DEG = 5.0f;        // re-arm once held within this...
constexpr uint32_t RESTART_HOLD_TICKS = 100;    // ...for 0.5 s

// ---- Mechanics ----
constexpr float WHEEL_RADIUS_M = 0.0335f;  // 67 mm wheel

// 11-line encoder x4 quadrature x 30:1 gearbox = 1320 counts per wheel rev.
constexpr float ENCODER_COUNTS_PER_REV = 11.0f * 4.0f * 30.0f;

constexpr float SPEED_FILTER = 0.7f;  // low-pass on measured wheel speed

// ---- Output limits ----
constexpr float MAX_MOTOR_DUTY = 1.0f;
constexpr float MAX_TARGET_TILT_DEG = 8.0f;
constexpr float ANGLE_INTEGRAL_LIMIT = 0.3f;  // duty
constexpr float SPEED_INTEGRAL_LIMIT = 6.0f;  // deg

// ---- Gains ----
// For the robot with nothing on it. They started from LQR (simulator/lqr_design.py) and
// were then tuned by hand. On the robot, the gain tuner replaces them straight away.

// Angle loop: deg -> duty. D term uses the gyro rate directly.
// With nothing on top, a Kd around 0.01 makes the robot buzz. Heavier loads can take more.
constexpr float ANGLE_KP = 0.178f;
constexpr float ANGLE_KI = 0.0f;
constexpr float ANGLE_KD = 0.0042f;

// Speed loop: m/s -> target tilt in deg. The I term acts on position error.
constexpr float SPEED_KP = 15.8f;
constexpr float SPEED_KI = 5.0f;
constexpr float SPEED_KD = 0.0f;

constexpr float PI = 3.14159265f;
constexpr float DEG_PER_RAD = 180.0f / PI;
constexpr float RAD_PER_DEG = PI / 180.0f;

}  // namespace config

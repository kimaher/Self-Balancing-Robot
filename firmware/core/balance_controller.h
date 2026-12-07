// Balance controller: tilt estimation, cascaded PID and safety logic.
// Call step() once per control tick (config::DT).
//
//   target speed -> [speed PID, 50 Hz] -> target tilt -> [angle PID, 200 Hz] -> motors
//                        ^ wheel speed (encoders)          ^ tilt (IMU)
#pragma once

#include <stdint.h>

#include "complementary_filter.h"
#include "pid.h"
#include "robot_hardware.h"

enum class ControllerState : int32_t {
    Calibrating = 0,        // measuring gyro bias, motors off
    WaitingForUpright = 1,  // motors off until held upright
    Balancing = 2,
};

// Plain-data snapshot for logging; mirrored by ctypes in robot_lib.py.
struct ControllerTelemetry {
    int32_t state;
    int32_t safetyTrips;
    float angleDeg;
    float accelAngleDeg;
    float gyroRateDps;
    float targetAngleDeg;
    float wheelSpeedMps;
    float motorDuty;
};

class BalanceController {
public:
    BalanceController();

    void reset();  // back to power-up state (recalibrates)
    void step(RobotHardware& hw);

    void setAngleGains(const PidGains& gains);
    void setSpeedGains(const PidGains& gains);
    PidGains angleGains() const;
    PidGains speedGains() const;
    void setFilterAlpha(float alpha);
    float filterAlpha() const;
    void setTargetSpeed(float speedMps);

    ControllerState state() const;
    ControllerTelemetry telemetry() const;

private:
    void stepCalibrating(const ImuData& imu, RobotHardware& hw);
    void stepWaitingForUpright(const EncoderData& encoders, RobotHardware& hw);
    void stepBalancing(const EncoderData& encoders, RobotHardware& hw);

    void startBalancing(const EncoderData& encoders);
    void stopMotors(RobotHardware& hw);
    float measureWheelSpeed(const EncoderData& encoders);

    ControllerState state_;

    ComplementaryFilter filter_;
    Pid anglePid_;
    Pid speedPid_;

    uint32_t calibrationSamples_;
    float gyroSumDps_;
    float accelSumDeg_;
    float gyroBiasDps_;

    float angleDeg_;
    float accelAngleDeg_;
    float gyroRateDps_;

    uint32_t tickCounter_;
    EncoderData lastEncoders_;
    float angleAtLastSpeedDeg_;
    float wheelSpeedMps_;
    float targetSpeedMps_;
    float targetAngleDeg_;

    uint32_t uprightTicks_;
    int32_t safetyTrips_;

    float motorDuty_;
};

#include "balance_controller.h"

#include <math.h>

#include "config.h"

BalanceController::BalanceController() {
    anglePid_.setOutputLimit(config::MAX_MOTOR_DUTY);
    anglePid_.setIntegralLimit(config::ANGLE_INTEGRAL_LIMIT);
    speedPid_.setOutputLimit(config::MAX_TARGET_TILT_DEG);
    speedPid_.setIntegralLimit(config::SPEED_INTEGRAL_LIMIT);

    anglePid_.setGains(PidGains{config::ANGLE_KP, config::ANGLE_KI, config::ANGLE_KD});
    speedPid_.setGains(PidGains{config::SPEED_KP, config::SPEED_KI, config::SPEED_KD});

    reset();
}

void BalanceController::reset() {
    state_ = ControllerState::Calibrating;

    anglePid_.reset();
    speedPid_.reset();
    filter_.reset(0.0f);

    calibrationSamples_ = 0;
    gyroSumDps_ = 0.0f;
    accelSumDeg_ = 0.0f;
    gyroBiasDps_ = 0.0f;

    angleDeg_ = 0.0f;
    accelAngleDeg_ = 0.0f;
    gyroRateDps_ = 0.0f;

    tickCounter_ = 0;
    lastEncoders_ = EncoderData{0, 0};
    angleAtLastSpeedDeg_ = 0.0f;
    wheelSpeedMps_ = 0.0f;
    targetSpeedMps_ = 0.0f;
    targetAngleDeg_ = 0.0f;

    uprightTicks_ = 0;
    safetyTrips_ = 0;
    motorDuty_ = 0.0f;
}

void BalanceController::step(RobotHardware& hw) {
    ImuData imu;
    if (!hw.readImu(imu)) {
        // Can't balance without an angle: stop, and re-arm only once upright again.
        stopMotors(hw);
        if (state_ == ControllerState::Balancing) {
            state_ = ControllerState::WaitingForUpright;
            uprightTicks_ = 0;
        }
        return;
    }
    const EncoderData encoders = hw.readEncoders();

    if (state_ == ControllerState::Calibrating) {
        stepCalibrating(imu, hw);
        return;
    }

    gyroRateDps_ = imu.gyroY_dps - gyroBiasDps_;
    accelAngleDeg_ = accelPitchDeg(imu.accelX_g, imu.accelZ_g);
    angleDeg_ = filter_.update(accelAngleDeg_, gyroRateDps_, config::DT);

    switch (state_) {
        case ControllerState::WaitingForUpright:
            stepWaitingForUpright(encoders, hw);
            break;
        case ControllerState::Balancing:
            stepBalancing(encoders, hw);
            break;
        case ControllerState::Calibrating:
            break;
    }
}

// Averages the gyro (bias) and accelerometer angle (filter start point)
// while the robot is held still.
void BalanceController::stepCalibrating(const ImuData& imu, RobotHardware& hw) {
    stopMotors(hw);

    gyroSumDps_ += imu.gyroY_dps;
    accelSumDeg_ += accelPitchDeg(imu.accelX_g, imu.accelZ_g);
    calibrationSamples_++;

    if (calibrationSamples_ >= config::GYRO_CAL_SAMPLES) {
        const float n = static_cast<float>(calibrationSamples_);
        gyroBiasDps_ = gyroSumDps_ / n;
        filter_.reset(accelSumDeg_ / n);

        state_ = ControllerState::WaitingForUpright;
        uprightTicks_ = 0;
    }
}

// Arms only after being held near upright for RESTART_HOLD_TICKS in a row.
void BalanceController::stepWaitingForUpright(const EncoderData& encoders,
                                              RobotHardware& hw) {
    stopMotors(hw);

    if (fabsf(angleDeg_) < config::RESTART_TILT_DEG) {
        uprightTicks_++;
    } else {
        uprightTicks_ = 0;
    }

    if (uprightTicks_ >= config::RESTART_HOLD_TICKS) {
        startBalancing(encoders);
    }
}

void BalanceController::stepBalancing(const EncoderData& encoders, RobotHardware& hw) {
    // Past MAX_TILT_DEG it can't recover: cut the motors.
    if (fabsf(angleDeg_) > config::MAX_TILT_DEG) {
        stopMotors(hw);
        state_ = ControllerState::WaitingForUpright;
        uprightTicks_ = 0;
        safetyTrips_++;
        return;
    }

    // Outer loop: speed error -> target tilt. Going too fast forward gives a
    // negative error, so the target tilt is backwards. The I term integrates
    // speed error, i.e. position, so the robot also returns to its start point.
    tickCounter_++;
    if (tickCounter_ >= config::SPEED_LOOP_DIVIDER) {
        tickCounter_ = 0;
        wheelSpeedMps_ = measureWheelSpeed(encoders);
        const float speedError = targetSpeedMps_ - wheelSpeedMps_;
        targetAngleDeg_ = speedPid_.update(speedError, config::SPEED_LOOP_DT);
    }

    // Inner loop: leaning further forward than the target gives positive
    // duty, driving the wheels back under the body. The gyro rate is used
    // as the error rate (the target changes slowly by comparison).
    const float angleError = angleDeg_ - targetAngleDeg_;
    motorDuty_ = anglePid_.update(angleError, gyroRateDps_, config::DT);

    hw.setMotorPwm(motorDuty_, motorDuty_);
}

void BalanceController::startBalancing(const EncoderData& encoders) {
    anglePid_.reset();
    speedPid_.reset();
    tickCounter_ = 0;
    lastEncoders_ = encoders;
    angleAtLastSpeedDeg_ = angleDeg_;
    wheelSpeedMps_ = 0.0f;
    targetAngleDeg_ = 0.0f;
    state_ = ControllerState::Balancing;
}

void BalanceController::stopMotors(RobotHardware& hw) {
    motorDuty_ = 0.0f;
    hw.setMotorPwm(0.0f, 0.0f);
}

// Ground speed of the axle since the last speed-loop update, low-pass filtered.
float BalanceController::measureWheelSpeed(const EncoderData& encoders) {
    const int32_t leftDelta = encoders.leftCounts - lastEncoders_.leftCounts;
    const int32_t rightDelta = encoders.rightCounts - lastEncoders_.rightCounts;
    lastEncoders_ = encoders;

    const float avgCounts = 0.5f * static_cast<float>(leftDelta + rightDelta);
    const float encoderDeg = avgCounts * (360.0f / config::ENCODER_COUNTS_PER_REV);

    // Encoders measure wheel rotation relative to the body; add the body's
    // own pitch change to get rotation relative to the ground.
    const float bodyDeg = angleDeg_ - angleAtLastSpeedDeg_;
    angleAtLastSpeedDeg_ = angleDeg_;
    const float wheelDeg = encoderDeg + bodyDeg;

    const float rawSpeed =
        wheelDeg * config::RAD_PER_DEG * config::WHEEL_RADIUS_M / config::SPEED_LOOP_DT;

    return config::SPEED_FILTER * wheelSpeedMps_ + (1.0f - config::SPEED_FILTER) * rawSpeed;
}

void BalanceController::setAngleGains(const PidGains& gains) { anglePid_.setGains(gains); }
void BalanceController::setSpeedGains(const PidGains& gains) { speedPid_.setGains(gains); }
PidGains BalanceController::angleGains() const { return anglePid_.gains(); }
PidGains BalanceController::speedGains() const { return speedPid_.gains(); }
void BalanceController::setFilterAlpha(float alpha) { filter_.setAlpha(alpha); }
float BalanceController::filterAlpha() const { return filter_.alpha(); }
void BalanceController::setTargetSpeed(float speedMps) { targetSpeedMps_ = speedMps; }
ControllerState BalanceController::state() const { return state_; }

ControllerTelemetry BalanceController::telemetry() const {
    ControllerTelemetry t;
    t.state = static_cast<int32_t>(state_);
    t.safetyTrips = safetyTrips_;
    t.angleDeg = angleDeg_;
    t.accelAngleDeg = accelAngleDeg_;
    t.gyroRateDps = gyroRateDps_;
    t.targetAngleDeg = targetAngleDeg_;
    t.wheelSpeedMps = wheelSpeedMps_;
    t.motorDuty = motorDuty_;
    return t;
}

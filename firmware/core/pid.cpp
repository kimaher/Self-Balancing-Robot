#include "pid.h"

namespace {

float clampSymmetric(float value, float limit) {
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

}  // namespace

Pid::Pid()
    : gains_{0.0f, 0.0f, 0.0f},
      integralTerm_(0.0f),
      integralLimit_(0.0f),
      outputLimit_(0.0f),
      previousError_(0.0f),
      hasPreviousError_(false) {}

void Pid::setGains(const PidGains& gains) {
    gains_ = gains;
}

PidGains Pid::gains() const {
    return gains_;
}

void Pid::setOutputLimit(float limit) {
    outputLimit_ = limit;
}

void Pid::setIntegralLimit(float limit) {
    integralLimit_ = limit;
}

void Pid::reset() {
    integralTerm_ = 0.0f;
    previousError_ = 0.0f;
    hasPreviousError_ = false;
}

float Pid::update(float error, float errorRate, float dt) {
    const float pTerm = gains_.kp * error;

    // Accumulate ki*error*dt (not error*dt) so retuning ki doesn't step the output.
    integralTerm_ += gains_.ki * error * dt;
    integralTerm_ = clampSymmetric(integralTerm_, integralLimit_);

    const float dTerm = gains_.kd * errorRate;

    return clampSymmetric(pTerm + integralTerm_ + dTerm, outputLimit_);
}

float Pid::update(float error, float dt) {
    // No rate on the first call after reset, to avoid a derivative kick.
    float errorRate = 0.0f;
    if (hasPreviousError_) {
        errorRate = (error - previousError_) / dt;
    }
    previousError_ = error;
    hasPreviousError_ = true;

    return update(error, errorRate, dt);
}

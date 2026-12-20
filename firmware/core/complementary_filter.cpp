#include "complementary_filter.h"

#include <math.h>

#include "config.h"

float accelPitchDeg(float accelX_g, float accelZ_g) {
    return atan2f(-accelX_g, accelZ_g) * config::DEG_PER_RAD;
}

ComplementaryFilter::ComplementaryFilter()
    : alpha_(config::FILTER_ALPHA), angleDeg_(0.0f) {}

void ComplementaryFilter::reset(float initialAngleDeg) {
    angleDeg_ = initialAngleDeg;
}

void ComplementaryFilter::setAlpha(float alpha) {
    alpha_ = alpha;
}

float ComplementaryFilter::alpha() const {
    return alpha_;
}

float ComplementaryFilter::update(float accelAngleDeg, float gyroRateDps, float dt) {
    const float gyroAngleDeg = angleDeg_ + gyroRateDps * dt;
    angleDeg_ = alpha_ * gyroAngleDeg + (1.0f - alpha_) * accelAngleDeg; // first term is the lean angle estimate from the gyro, second term is the lean angle estimate from the accelerometer. The alpha value determines how much weight is given to each estimate.
    return angleDeg_;
}

float ComplementaryFilter::angleDeg() const {
    return angleDeg_;
}

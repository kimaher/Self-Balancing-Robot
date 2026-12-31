#include "gain_tuner.h"

#include <math.h>

#include "config.h"

namespace {

constexpr float B_BARE = -189.0f;

// Shake = how much the tilt rate changes from one tick to the next, averaged over
// about the last half second.
constexpr float SHAKE_AVERAGING = 0.01f;

constexpr float TOO_MUCH_SHAKE = 2.0f;  // [deg/s per tick]
constexpr float TOO_MUCH_SWAY = 1.0f;   // [cm in one second]

// How long it has to last, without a break, before it measures. Sway needs longer:
// after a push the robot can roll for 5 s before it is back.
constexpr uint32_t SHAKE_SECONDS = 4;
constexpr uint32_t SWAY_SECONDS = 8;

constexpr uint32_t TICKS_PER_SECOND = 200;

constexpr float CM_PER_COUNT =
    100.0f * 2.0f * config::PI * config::WHEEL_RADIUS_M / config::ENCODER_COUNTS_PER_REV;

// The a that loads with this b usually have. The measured a is less accurate, and the
// gains hardly depend on it. The line fits 800 loads in the sim.
float typicalA(float b) {
    const float a = 23.0f - 0.5f * b;
    return a < 76.0f ? a : 76.0f;
}

}  // namespace

GainTuner::GainTuner(float bCorrection) : bCorrection_(bCorrection) {
    reset();
}

void GainTuner::reset() {
    shake_ = 0.0f;
    sway_ = 0.0f;
    lastTiltRate_ = 0.0f;
    setB(B_BARE);
    startWatching();
}

void GainTuner::startWatching() {
    wiggling_ = false;
    ticks_ = 0;
    shakingSeconds_ = 0;
    swayingSeconds_ = 0;
}

void GainTuner::setB(float b) {
    b_ = b;
    networkGains(typicalA(b), b, gains_);  // writes the new gains into gains_
}

bool GainTuner::addSample(float tiltDeg, float tiltRateDps, float duty,
                          int32_t leftCounts, int32_t rightCounts) {
    const float change = fabsf(tiltRateDps - lastTiltRate_);
    shake_ += SHAKE_AVERAGING * (change - shake_);
    lastTiltRate_ = tiltRateDps;

    if (wiggling_) {
        return measure(tiltDeg, tiltRateDps, duty, leftCounts, rightCounts);
    }
    watch(0.5f * static_cast<float>(leftCounts + rightCounts));
    return false;
}

// Counts the seconds it has been shaking and swaying, and starts the wiggle if either
// goes on for too long.
void GainTuner::watch(float wheelCounts) {
    if (ticks_ == 0) {
        lowestCounts_ = wheelCounts;
        highestCounts_ = wheelCounts;
    }
    if (wheelCounts < lowestCounts_) {
        lowestCounts_ = wheelCounts;
    }
    if (wheelCounts > highestCounts_) {
        highestCounts_ = wheelCounts;
    }

    ticks_++;
    if (ticks_ < TICKS_PER_SECOND) {
        return;
    }
    ticks_ = 0;

    sway_ = (highestCounts_ - lowestCounts_) * CM_PER_COUNT;

    if (shake_ > TOO_MUCH_SHAKE) {
        shakingSeconds_++;
    } else {
        shakingSeconds_ = 0;
    }
    if (sway_ > TOO_MUCH_SWAY) {
        swayingSeconds_++;
    } else {
        swayingSeconds_ = 0;
    }

    if (shakingSeconds_ >= SHAKE_SECONDS || swayingSeconds_ >= SWAY_SECONDS) {
        estimator_.reset();
        wiggling_ = true;
    }
}

// Returns true once it has measured b and changed the gains.
bool GainTuner::measure(float tiltDeg, float tiltRateDps, float duty,
                        int32_t leftCounts, int32_t rightCounts) {
    estimator_.addSample(tiltDeg, tiltRateDps, duty, leftCounts, rightCounts);
    if (!estimator_.done()) {
        return false;
    }
    startWatching();

    float a;
    float b;
    if (!estimator_.estimate(a, b)) {
        return false;  // impossible answer: keep these gains, and try again if needed
    }
    setB(b * bCorrection_);
    return true;
}

float GainTuner::wiggleSpeed() const {
    return wiggling_ ? estimator_.wiggleSpeed() : 0.0f;
}

CascadeGains GainTuner::gains() const { return gains_; }
float GainTuner::b() const { return b_; }
float GainTuner::shake() const { return shake_; }
float GainTuner::sway() const { return sway_; }
bool GainTuner::wiggling() const { return wiggling_; }

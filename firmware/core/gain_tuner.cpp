#include "gain_tuner.h"

#include <math.h>

namespace {

constexpr float B_BARE = -195.0f;
constexpr float B_BOTTLE = -44.0f;  // 1.55 kg, 30 cm
constexpr float B_LIGHTEST = -250.0f;  // the network treats anything beyond as this

// Build up from bare to bottle in 6 s, a small step every 0.1 s.
constexpr uint32_t TICKS_PER_STEP = 20;
constexpr float B_STEP = (B_BOTTLE - B_BARE) / 60.0f;

// Shake = how much the tilt rate changes from one tick to the next, averaged over
// about the last half second.
constexpr float SHAKE_AVERAGING = 0.01f;
constexpr float TOO_MUCH_SHAKE = 1.0f;  // [deg/s per tick]

// Once settled, the shaking has to last this long before it measures again. After a
// push the shaking is gone sooner than that.
constexpr uint32_t WAIT_TICKS = 400;  // 2 s

constexpr uint32_t MEASURE_TICKS = 220;  // 1.1 s
constexpr float LIGHTER = 1.10f;  // lighter load = b further from 0

// The a that loads with this b usually have. Measuring a needs more movement than
// there is, and the gains hardly depend on it. The line fits 800 loads in the sim.
float typicalA(float b) {
    const float a = 23.0f - 0.5f * b;
    return a < 76.0f ? a : 76.0f;
}

}  // namespace

GainTuner::GainTuner() {
    reset();
}

void GainTuner::reset() {
    shake_ = 0.0f;
    lastTiltRate_ = 0.0f;
    ticks_ = 0;
    measuredTicks_ = 0;
    shakingTicks_ = 0;
    settled_ = false;
    setB(B_BARE);
}

bool GainTuner::setB(float b) {
    b_ = b;
    return networkGains(typicalA(b), b, gains_);
}

bool GainTuner::addSample(float tiltDeg, float tiltRateDps, float duty,
                          int32_t leftCounts, int32_t rightCounts) {
    ticks_++;
    if (ticks_ > 1) {
        const float change = fabsf(tiltRateDps - lastTiltRate_);
        shake_ += SHAKE_AVERAGING * (change - shake_);
    }
    lastTiltRate_ = tiltRateDps;
    const bool shaking = shake_ > TOO_MUCH_SHAKE;

    if (measuredTicks_ > 0) {
        estimator_.addSample(tiltDeg, tiltRateDps, duty, leftCounts, rightCounts);
        measuredTicks_++;
        if (measuredTicks_ <= MEASURE_TICKS) {
            return false;
        }
        measuredTicks_ = 0;

        if (!shaking) {
            return false;  // it stopped by itself, so it was only a push
        }

        float newB = b_;
        float measuredB;
        if (estimator_.estimate(measuredB)) {
            newB = measuredB;
        }
        // Still about the same b, but these gains make it shake: go a bit lighter.
        // (b is negative, so lighter is the smaller number.)
        const float lighter = b_ * LIGHTER;
        const float heavier = b_ / LIGHTER;
        if (newB > lighter && newB < heavier) {
            newB = lighter;
        }
        if (newB < B_LIGHTEST) {
            newB = B_LIGHTEST;
        }
        settled_ = true;
        return setB(newB);
    }

    if (shaking) {
        shakingTicks_++;
        if (settled_ && shakingTicks_ < WAIT_TICKS) {
            return false;  // maybe only a push
        }
        shakingTicks_ = 0;
        estimator_.reset();
        measuredTicks_ = 1;
        return false;
    }
    shakingTicks_ = 0;

    if (!settled_ && ticks_ % TICKS_PER_STEP == 0) {
        const float heavier = b_ + B_STEP;
        if (heavier >= B_BOTTLE) {
            settled_ = true;
            return setB(B_BOTTLE);
        }
        return setB(heavier);
    }
    return false;
}

CascadeGains GainTuner::gains() const { return gains_; }
float GainTuner::b() const { return b_; }
float GainTuner::shake() const { return shake_; }
bool GainTuner::settled() const { return settled_; }

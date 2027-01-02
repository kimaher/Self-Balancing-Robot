// Finds the right gains for whatever is standing on the robot.
//
//   1. Start with the gains for the robot with nothing on it.
//   2. Every second, check if the robot is shaking (gains too strong) or swaying back
//      and forth (gains too weak).
//   3. After 4 s of shaking or 8 s of swaying, wiggle for 3.5 s to measure b, which says
//      how strongly the motors tip the robot (see load_estimator.h and gain_network.h).
//   4. Use the gains for that b, stop wiggling, and go back to 2.
// The effects of a light push are over sooner, so it doesn't start a measurement. A hard
// one can, because the robot is still rolling a little after 8 s. That does no harm: it
// measures the same b again and keeps practically the same gains.
//
// On the robot, call addSample() from the main loop, not from the 200 Hz interrupt.
#pragma once

#include <stdint.h>

#include "gain_network.h"
#include "load_estimator.h"

class GainTuner {
public:
    GainTuner();

    // Start again from step 1. Call this whenever the robot isn't balancing.
    void reset();

    // Call once for every control tick, with nothing left out. Returns true if the
    // gains changed and have to be given to the controller.
    bool addSample(float tiltDeg, float tiltRateDps, float duty,
                   int32_t leftCounts, int32_t rightCounts);

    // Give this to the controller as its target speed [m/s]. 0 when not wiggling.
    float wiggleSpeed() const;

    CascadeGains gains() const;
    float b() const;         // the b that the gains are for
    float shake() const;     // how much the robot shakes [deg/s per tick]
    float sway() const;      // how far the wheels rolled in the last full second [cm]
    bool wiggling() const;

private:
    void setB(float b);
    void watch(float wheelCounts);
    bool measure(float tiltDeg, float tiltRateDps, float duty,
                 int32_t leftCounts, int32_t rightCounts);
    void startWatching();

    LoadEstimator estimator_;
    CascadeGains gains_;
    float b_;
    bool wiggling_;

    float shake_;
    float sway_;
    float lastTiltRate_;
    float lowestCounts_;       // how far the wheels turned each way in this second
    float highestCounts_;
    uint32_t ticks_;           // in this second
    uint32_t shakingSeconds_;  // in a row
    uint32_t swayingSeconds_;  // in a row
};

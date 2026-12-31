// Finds the right gains for whatever is standing on the robot.
//
// It keeps one number: its guess of b, how strongly the motors tip the robot (see
// gain_network.h). The gains always follow from that guess.
//   1. Start by guessing there is nothing on top, which gives gentle gains.
//   2. Slowly guess a heavier load, which makes the gains stronger.
//   3. If the robot starts to shake, the gains are too strong for its load. Shaking is
//      also what LoadEstimator needs to measure b, so measure it and use that.
//   4. If it never shakes, stop at a full 1.55 kg water bottle.
// It keeps watching afterwards: if the robot shakes again (somebody took the load
// off), it measures again. Shaking that is gone within 2 s was only a push.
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

    CascadeGains gains() const;
    float b() const;          // the current guess
    float shake() const;      // how much the robot shakes [deg/s per tick]
    bool settled() const;     // true once it has stopped changing the gains

private:
    bool setB(float b);

    LoadEstimator estimator_;
    CascadeGains gains_;
    float b_;
    float shake_;
    float lastTiltRate_;
    uint32_t ticks_;
    uint32_t measuredTicks_;  // 0 = not measuring
    uint32_t shakingTicks_;   // how long it has been shaking without a break
    bool settled_;
};

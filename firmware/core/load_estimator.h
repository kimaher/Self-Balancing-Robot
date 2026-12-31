// Works out b of  theta_ddot ~= a * theta + b * duty  (how strongly the motors tip the
// robot) from how the robot moves, so gain_network.h can pick the gains for whatever
// is standing on it. Used by gain_tuner.h.
//
// It only works while the robot shakes: standing still teaches it nothing.
//
// How: for each 60 ms stretch of time it writes down one equation,
//     change in tilt rate / 60 ms = a * tilt + b * duty
//                                   + c * wheel speed + d * friction + e
// and then finds the five numbers that fit all the equations best (least squares).
// Only b is wanted, but without the others b comes out wrong:
//     a: tipping over speeds itself up
//     c: a spinning motor pushes less       d: friction changes sign with direction
//     e: "upright" is not exactly 0 deg
//
// On the robot, addSample() is too slow for the 200 Hz interrupt: save the samples
// there and call it from the main loop.
#pragma once

#include <stdint.h>

class LoadEstimator {
public:
    LoadEstimator();

    // Forget everything and start a new measurement.
    void reset();

    // Call once for every control tick, with nothing left out. duty is the one
    // calculated from this tilt. The counts are the running totals of both wheels.
    void addSample(float tiltDeg, float tiltRateDps, float duty,
                   int32_t leftCounts, int32_t rightCounts);

    // The best b so far, in the units gain_network.h wants. Returns false and leaves
    // it alone if there is too little data (about 1 s) or the answer is impossible.
    bool estimate(float& b) const;

private:
    static constexpr int WINDOW = 12;  // ticks in one equation (60 ms)
    static constexpr int UNKNOWNS = 5;

    struct Sample {
        float tilt;         // [rad]
        float tiltRate;     // [rad/s]
        float motorDuty;    // what the motors were giving, not what was asked for
        float wheelCounts;  // average of both wheels, since the measurement started
    };

    float dutyAtMotors(float newDuty);
    void addEquation();

    Sample history_[WINDOW + 1];  // oldest first
    float lastDuties_[3];         // commands from 1, 2 and 3 ticks ago
    int32_t firstLeftCounts_;
    int32_t firstRightCounts_;
    uint32_t samples_;

    // Sums over all equations: inputs times inputs, and inputs times answer.
    float inputSums_[UNKNOWNS][UNKNOWNS];
    float answerSums_[UNKNOWNS];
};

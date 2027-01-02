// Works out b of  theta_ddot ~= a * theta + b * duty  from how the robot moves, so
// gain_tuner.h can pick the gains for whatever is standing on it.
//
// Standing still teaches it nothing, so the robot has to wiggle a few cm back and
// forth while it measures. One measurement:
//     estimator.reset();
//     every tick while balancing, until estimator.done():
//         controller.setTargetSpeed(estimator.wiggleSpeed());
//         controller.step(hw);
//         estimator.addSample(...);
//     estimator.estimate(b);
//
// How: for each 60 ms stretch of time it writes down one equation,
//     change in tilt rate / 60 ms = b * duty + tilt term
//                                   + c * wheel speed + d * friction + e
// and then finds the five numbers that fit all the equations best (least squares).
// Only b is wanted, but without the other four it comes out wrong:
//     tilt: a leaning robot tips further by itself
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

    // True once there is enough data for a good answer (3.5 s).
    bool done() const;

    // Target speed that makes the robot wiggle, 0 when done [m/s].
    float wiggleSpeed() const;

    // The best b so far, in the units gain_network.h wants. Returns false and
    // leaves it alone if there is too little data or the answer is impossible,
    // usually because the robot was pushed: then measure again.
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

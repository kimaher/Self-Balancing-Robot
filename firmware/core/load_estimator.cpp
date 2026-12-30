#include "load_estimator.h"

#include <math.h>

#include "config.h"

namespace {

// ---- What the motors do, same numbers as simulator/physics.py ----
constexpr float MOTOR_DELAY_TICKS = 0.0136f / config::DT;  // 2.72
constexpr float SMALL_DUTY_BOOST = 0.031f;  // small duties push harder than expected
constexpr float BOOST_RANGE = 0.034f;

// ---- Measurement ----
constexpr uint32_t SKIP_SAMPLES = 300;  // 1.5 s to let go of the robot and let it settle
constexpr uint32_t MEASURE_SAMPLES = 600;  // 3 s
constexpr uint32_t MIN_SAMPLES = 200;      // 1 s before the first estimate

// No load in the sim gives an a above 110. Higher means somebody pushed the robot.
constexpr float MAX_A = 1150.0f;

// Quicker changes of direction give a worse a.
constexpr float WIGGLE_SPEED_MPS = 0.08f;
constexpr uint32_t WIGGLE_TICKS = 80;  // change direction every 0.4 s

}  // namespace

LoadEstimator::LoadEstimator() {
    reset();
}

void LoadEstimator::reset() {
    for (int i = 0; i <= WINDOW; i++) {
        history_[i] = Sample{0.0f, 0.0f, 0.0f, 0.0f};
    }
    for (int i = 0; i < 3; i++) {
        lastDuties_[i] = 0.0f;
    }
    firstLeftCounts_ = 0;
    firstRightCounts_ = 0;
    samples_ = 0;

    for (int row = 0; row < UNKNOWNS; row++) {
        for (int col = 0; col < UNKNOWNS; col++) {
            inputSums_[row][col] = 0.0f;
        }
        answerSums_[row] = 0.0f;
    }
}

bool LoadEstimator::done() const {
    return samples_ >= SKIP_SAMPLES + MEASURE_SAMPLES;
}

float LoadEstimator::wiggleSpeed() const {
    if (done()) {
        return 0.0f;
    }
    const bool forward = (samples_ / WIGGLE_TICKS) % 2 == 1;
    return 0.0f;
    //return forward ? WIGGLE_SPEED_MPS : -WIGGLE_SPEED_MPS;
}

void LoadEstimator::addSample(float tiltDeg, float tiltRateDps, float duty,
                              int32_t leftCounts, int32_t rightCounts) {
    if (done()) {
        return;
    }
    if (samples_ == 0) {
        firstLeftCounts_ = leftCounts;
        firstRightCounts_ = rightCounts;
    }

    // Drop the oldest sample and put the new one at the end.
    for (int i = 0; i < WINDOW; i++) {
        history_[i] = history_[i + 1];
    }
    Sample& newest = history_[WINDOW];
    newest.tilt = tiltDeg * config::RAD_PER_DEG;
    newest.tiltRate = tiltRateDps * config::RAD_PER_DEG;
    newest.motorDuty = dutyAtMotors(duty);
    newest.wheelCounts = 0.5f * static_cast<float>((leftCounts - firstLeftCounts_) +
                                                   (rightCounts - firstRightCounts_));

    samples_++;
    if (samples_ > SKIP_SAMPLES) {
        addEquation();
    }
}

// The motors give what was asked for 2.72 ticks ago: mostly the command from 3
// ticks ago, and for the last part of the tick already the one from 2 ticks ago.
float LoadEstimator::dutyAtMotors(float newDuty) {
    const float older = MOTOR_DELAY_TICKS - 2.0f;  // 0.72
    const float duty = older * lastDuties_[2] + (1.0f - older) * lastDuties_[1];

    lastDuties_[2] = lastDuties_[1];
    lastDuties_[1] = lastDuties_[0];
    lastDuties_[0] = newDuty;

    return duty + SMALL_DUTY_BOOST * tanhf(duty / BOOST_RANGE);
}

void LoadEstimator::addEquation() {
    const Sample& oldest = history_[0];
    const Sample& newest = history_[WINDOW];
    const float seconds = WINDOW * config::DT; // 60ms

    // Averages over the window. The newest sample only marks where it ends.
    float tilt = 0.0f;
    float duty = 0.0f;
    for (int i = 0; i < WINDOW; i++) {
        tilt += history_[i].tilt;
        duty += history_[i].motorDuty;
    }
    tilt /= WINDOW;
    duty /= WINDOW;

    const float turns =
        (newest.wheelCounts - oldest.wheelCounts) / config::ENCODER_COUNTS_PER_REV;
    const float turnsPerSecond = turns / seconds;
    const float radPerSecond = turnsPerSecond * 2.0f * config::PI;
    // -1 or 1 for the direction, but changing smoothly through 0.
    const float friction = tanhf(radPerSecond / 0.3f);

    const float inputs[UNKNOWNS] = {tilt, duty, turnsPerSecond, friction, 1.0f};
    const float answer = (newest.tiltRate - oldest.tiltRate) / seconds;

    for (int row = 0; row < UNKNOWNS; row++) {
        for (int col = 0; col < UNKNOWNS; col++) {
            inputSums_[row][col] += inputs[row] * inputs[col];
        }
        answerSums_[row] += inputs[row] * answer;
    }
}

// Least squares says the best fit solves  inputSums * unknowns = answerSums:
// five equations with five unknowns, solved the way you would by hand.
bool LoadEstimator::estimate(float& a, float& b) const {
    if (samples_ < SKIP_SAMPLES + MIN_SAMPLES) {
        return false;
    }

    // Work on a copy, with the answers as an extra column.
    float table[UNKNOWNS][UNKNOWNS + 1];
    for (int row = 0; row < UNKNOWNS; row++) {
        for (int col = 0; col < UNKNOWNS; col++) {
            table[row][col] = inputSums_[row][col];
        }
        table[row][UNKNOWNS] = answerSums_[row];
    }

    // Subtract multiples of each row from the rows above it until every row
    // only has the unknowns up to its own number. Going from the last unknown to
    // the first leaves a (unknown 0) alone in row 0.
    for (int pivot = UNKNOWNS - 1; pivot > 0; pivot--) { // this solves a 5 variable system of linear equations.
        if (!(table[pivot][pivot] > 0.0f)) {
            return false;  // e.g. the wheels never moved
        }
        for (int row = 0; row < pivot; row++) {
            const float factor = table[row][pivot] / table[pivot][pivot];
            for (int col = 0; col < UNKNOWNS; col++) {
                table[row][col] -= factor * table[pivot][col];
            }
            table[row][UNKNOWNS] -= factor * table[pivot][UNKNOWNS];
        }
    }
    if (!(table[0][0] > 0.0f)) {
        return false;
    }

    const float newA = table[0][UNKNOWNS] / table[0][0];
    const float newB = (table[1][UNKNOWNS] - table[1][0] * newA) / table[1][1];

    // Tipping over must speed itself up, and driving forward must tip it back.
    // Written so that NaN fails too.
    if (!(newA > 0.0f && newA < MAX_A && newB < 0.0f)) {
        return false;
    }
    a = newA;
    b = newB;
    return true;
}

// Tilt estimate from gyro + accelerometer:
//   angle = alpha * (angle + gyroRate * dt) + (1 - alpha) * accelAngle
// The gyro gives fast, smooth changes; the accelerometer removes long-term drift.
#pragma once

// Pitch from the accelerometer alone, positive = leaning forward.
float accelPitchDeg(float accelX_g, float accelZ_g);

class ComplementaryFilter {
public:
    ComplementaryFilter();

    void reset(float initialAngleDeg);
    void setAlpha(float alpha);
    float alpha() const;
    float update(float accelAngleDeg, float gyroRateDps, float dt);
    float angleDeg() const;

private:
    float alpha_;
    float angleDeg_;
};

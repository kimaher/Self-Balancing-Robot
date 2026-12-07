// PID controller with output and integral clamping.
#pragma once

struct PidGains {
    float kp;
    float ki;
    float kd;
};

class Pid {
public:
    Pid();

    void setGains(const PidGains& gains);
    PidGains gains() const;
    void setOutputLimit(float limit);
    void setIntegralLimit(float limit);
    void reset();

    // Uses a measured error rate for the D term (e.g. the gyro).
    float update(float error, float errorRate, float dt);
    // Estimates the error rate by differencing successive errors.
    float update(float error, float dt);

private:
    PidGains gains_;
    float integralTerm_;  // already scaled by ki
    float integralLimit_;
    float outputLimit_;
    float previousError_;
    bool hasPreviousError_;
};

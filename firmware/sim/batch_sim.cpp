// Fast closed-loop rollouts for gain search: a C++ port of simulator/physics.py
// (same equations, RK4, sensor model) around the real BalanceController.
// physics.py stays the reference; test_gain_network.py checks the two agree.
//
// batch_run() is thread-safe: every rollout owns its controller and RNG.
#include <math.h>
#include <stdint.h>

#include "../core/balance_controller.h"
#include "../core/config.h"

#if defined(_WIN32)
#define SIM_API extern "C" __declspec(dllexport)
#else
#define SIM_API extern "C" __attribute__((visibility("default")))
#endif

namespace {

constexpr double G = 9.81;
constexpr double PI_D = 3.14159265358979323846;
constexpr double RAD = PI_D / 180.0; // degrees to radians

// Field order is mirrored by PLANT_FIELDS in batch_sim.py.
struct Plant {
    double bodyMass, wheelMass, wheelRadius, comHeight, bodyInertia, wheelInertia, rotorInertia;
    double stallTorque, noLoadSpeed, friction;
    double imuHeight, pushHeight;
    double mountOffsetDeg, accelNoiseG, gyroNoiseDps, gyroBiasMaxDps, gyroBiasWalkDps;
    // Not in physics.py (0 = identical to it); for robustness only.
    double delayFraction;    // duty reaches the motor this fraction of a tick late, 0..1
    double coulombTorque;    // dry gearbox friction, both motors [N m]
    double motorLag;         // first-order lag from duty to torque [s]
    double imuLag;           // first-order low-pass inside the IMU (MPU6050 DLPF) [s]
};

// Mirrored by SCENARIO_FIELDS in batch_sim.py. Times are after release.
struct Scenario {
    double seed, initialTiltDeg;
    double push1Time, push1Force, push2Time, push2Force, pushDuration;
    double duration, targetSpeed;
};

struct Gains {
    double angleKp, angleKd, speedKp, speedKi;
};

// Mirrored by RESULT_FIELDS in batch_sim.py. Means are over the whole run.
struct Result {
    double x2, v2, theta2, duty2;  // mean squares (SI units, duty -1..1)
    double fell;                   // 1 if it fell or hit the safety cutoff
    double maxTiltDeg;
    double quietTiltRmsDeg;        // over the last second before push 1
    double chatter;                // mean |duty change| per tick
    double finalX, finalV, survived;
};

// splitmix64 + Box-Muller. Standard rng machinery might be too slow for many rollouts.
class Rng {
public:
    explicit Rng(uint64_t seed) : s_(seed * 0x9E3779B97F4A7C15ull + 0x1234567ull), has_(false), spare_(0) {}
    double uniform() { // always returns [0, 1) (never 1.0)
        uint64_t z = (s_ += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return static_cast<double>((z ^ (z >> 31)) >> 11) * (1.0 / 9007199254740992.0);
    }
    double gauss() { // returns a standard normal sample (mean 0, stddev 1)
        if (has_) {
            has_ = false;
            return spare_;
        }
        const double r = sqrt(-2.0 * log(1.0 - uniform()));
        const double a = 2.0 * PI_D * uniform();
        spare_ = r * sin(a);
        has_ = true;
        return r * cos(a);
    }

private:
    uint64_t s_;
    bool has_;
    double spare_;
};

struct State {
    double x, v, th, w;
};

void accelerations(const Plant& p, double v, double th, double w, double duty, double push,
                   double& vDot, double& wDot) {
    const double M = p.bodyMass, L = p.comHeight, r = p.wheelRadius;
    const double alphaDot = v / r - w; // how fast the wheels are turning relative to the body (rad/s)
    duty = duty > 1.0 ? 1.0 : (duty < -1.0 ? -1.0 : duty);
    double tau = 2.0 * (p.stallTorque * duty - p.stallTorque / p.noLoadSpeed * alphaDot)
                 - p.friction * alphaDot;
    if (p.coulombTorque > 0.0) {
        tau -= p.coulombTorque * tanh(alphaDot / 0.3);
    }
    const double s = sin(th), c = cos(th);
    const double J = p.rotorInertia;    // turns with alphaDot, see physics.py
    const double a11 = p.wheelMass + p.wheelInertia / (r * r) + M + J / (r * r); // kg, how hard the robot is to accelerate forward
    const double a12 = M * L * c - J / r; // how much moving and tilting affect each other. (kg m)
    const double a22 = p.bodyInertia + M * L * L + J; // kg m^2, how hard the robot is to tilt
    const double b1 = tau / r + M * L * s * w * w + push; // F(force along the ground) = tau/r + centripetal + external push
    const double b2 = M * G * L * s - tau + push * p.pushHeight * c; // torque about the axle.
    const double det = a11 * a22 - a12 * a12;
    vDot = (b1 * a22 - a12 * b2) / det;
    wDot = (a11 * b2 - a12 * b1) / det;
}

void rk4(const Plant& p, State& s, double h, double duty, double F) { // Runge-Kutta 4th order integration for one substep of size h. Updates s in place.
    double a1, b1, a2, b2, a3, b3, a4, b4;
    accelerations(p, s.v, s.th, s.w, duty, F, a1, b1);
    const double v2 = s.v + h / 2 * a1, w2 = s.w + h / 2 * b1;
    accelerations(p, v2, s.th + h / 2 * s.w, w2, duty, F, a2, b2);
    const double v3 = s.v + h / 2 * a2, w3 = s.w + h / 2 * b2;
    accelerations(p, v3, s.th + h / 2 * w2, w3, duty, F, a3, b3);
    const double v4 = s.v + h * a3, w4 = s.w + h * b3;
    accelerations(p, v4, s.th + h * w3, w4, duty, F, a4, b4);
    s.x += h / 6 * (s.v + 2 * v2 + 2 * v3 + v4);
    s.th += h / 6 * (s.w + 2 * w2 + 2 * w3 + w4);
    s.v += h / 6 * (a1 + 2 * a2 + 2 * a3 + a4);
    s.w += h / 6 * (b1 + 2 * b2 + 2 * b3 + b4);
}

class RolloutHardware : public RobotHardware {
public:
    ImuData imu = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
    EncoderData encoders = {0, 0};
    float duty = 0.0f;
    bool readImu(ImuData& out) override {
        out = imu;
        return true;
    }
    EncoderData readEncoders() override { return encoders; }
    void setMotorPwm(float left, float right) override { duty = 0.5f * (left + right); }
};

// trace (optional): one row per tick after release: x, v, theta, theta_rate, duty.
void rollout(const Plant& p, const Scenario& sc, const Gains& g, Result& out,
             double* trace, int traceTicks) {
    Rng rng(static_cast<uint64_t>(sc.seed));
    RolloutHardware hw;
    BalanceController ctrl;
    ctrl.setAngleGains(PidGains{static_cast<float>(g.angleKp), 0.0f, static_cast<float>(g.angleKd)});
    ctrl.setSpeedGains(PidGains{static_cast<float>(g.speedKp), static_cast<float>(g.speedKi), 0.0f});
    ctrl.setTargetSpeed(static_cast<float>(sc.targetSpeed));

    const double dt = 0.005, h = dt / 5;
    State s = {0.0, 0.0, sc.initialTiltDeg * RAD, 0.0};
    double vDot = 0.0, wDot = 0.0, prevDuty = 0.0;
    double motorDuty = 0.0;                            // duty after motorLag
    double imuAx = 0.0, imuAz = 0.0, imuRate = 0.0;    // IMU signals after imuLag
    const double motorKeep = p.motorLag > 0.0 ? exp(-h / p.motorLag) : 0.0;
    const double imuKeep = p.imuLag > 0.0 ? exp(-dt / p.imuLag) : 0.0;
    double bias = p.gyroBiasMaxDps * (2.0 * rng.uniform() - 1.0);
    const double mount = p.mountOffsetDeg * RAD;

    out = Result{}; // all fields zeroed
    bool held = true;
    int n = 0, quietN = 0;
    double quiet2 = 0.0;
    const int total = static_cast<int>(sc.duration / dt + 0.5);

    for (int tick = 0; n < total && tick < total + 2000; tick++) {
        // Sensors (SensorModel in physics.py).
        const double ax = vDot + p.imuHeight * (wDot * cos(s.th) - s.w * s.w * sin(s.th)); // acceleration of the IMU in the world frame horizontal direction.
        const double fz = G - p.imuHeight * (wDot * sin(s.th) + s.w * s.w * cos(s.th)); // acceleration of the IMU in the world frame vertical direction.
        const double tilt = s.th + mount;
        bias += p.gyroBiasWalkDps * rng.gauss();
        const double keep = tick > 0 ? imuKeep : 0.0;
        imuAx = keep * imuAx + (1.0 - keep) * (ax * cos(tilt) - fz * sin(tilt)) / G; // convert to IMU frame and normalize to g
        imuAz = keep * imuAz + (1.0 - keep) * (ax * sin(tilt) + fz * cos(tilt)) / G; // convert to IMU frame and normalize to g
        imuRate = keep * imuRate + (1.0 - keep) * s.w / RAD;
        hw.imu.accelX_g = static_cast<float>(imuAx + p.accelNoiseG * rng.gauss()); // set what we would expect the robot's real IMU to measure in testing, including noise.
        hw.imu.accelZ_g = static_cast<float>(imuAz + p.accelNoiseG * rng.gauss());
        hw.imu.gyroY_dps = static_cast<float>(imuRate + bias + p.gyroNoiseDps * rng.gauss());
        const double alpha = s.x / p.wheelRadius - s.th;
        const int32_t counts = static_cast<int32_t>(floor(alpha / (2 * PI_D) * 1320.0));
        hw.encoders = EncoderData{counts, counts};

        ctrl.step(hw);
        const double duty = hw.duty;
        if (held && ctrl.state() == ControllerState::Balancing) {
            held = false;
        }
        if (held) {
            continue;
        }

        const double t = n * dt;
        double F = 0.0;
        if (t >= sc.push1Time && t < sc.push1Time + sc.pushDuration) F += sc.push1Force;
        if (t >= sc.push2Time && t < sc.push2Time + sc.pushDuration) F += sc.push2Force;

        // With delay, the start of the tick still uses the previous duty.
        const double late = p.delayFraction * dt;
        for (int k = 0; k < 5; k++) {
            const double t0 = k * h;
            if (p.motorLag > 0.0) {
                // The lag state moves at substep resolution (1 ms).
                motorDuty = motorKeep * motorDuty + (1.0 - motorKeep) * (late > t0 + h / 2 ? prevDuty : duty);
                rk4(p, s, h, motorDuty, F);
            } else if (late >= t0 + h) {
                rk4(p, s, h, prevDuty, F);
            } else if (late > t0) {
                rk4(p, s, late - t0, prevDuty, F);
                rk4(p, s, t0 + h - late, duty, F);
            } else {
                rk4(p, s, h, duty, F);
            }
        }
        if (p.motorLag <= 0.0) motorDuty = duty;
        accelerations(p, s.v, s.th, s.w, motorDuty, F, vDot, wDot);

        if (trace != nullptr && n < traceTicks) {
            double* row = trace + 5 * n;
            row[0] = s.x; row[1] = s.v; row[2] = s.th; row[3] = s.w; row[4] = duty;
        }

        n++;
        out.x2 += s.x * s.x;
        out.v2 += (s.v - sc.targetSpeed) * (s.v - sc.targetSpeed);
        out.theta2 += s.th * s.th;
        out.duty2 += duty * duty;
        out.chatter += fabs(duty - prevDuty);
        prevDuty = duty;
        const double tiltDeg = fabs(s.th) / RAD;
        if (tiltDeg > out.maxTiltDeg) out.maxTiltDeg = tiltDeg;
        if (t >= sc.push1Time - 1.0 && t < sc.push1Time) {
            quiet2 += tiltDeg * tiltDeg;
            quietN++;
        }
        if (tiltDeg >= 80.0 || ctrl.state() != ControllerState::Balancing) {
            out.fell = 1.0;
            break;
        }
    }
    if (n > 0) {
        out.x2 /= n; out.v2 /= n; out.theta2 /= n; out.duty2 /= n; out.chatter /= n;
    }
    out.quietTiltRmsDeg = quietN > 0 ? sqrt(quiet2 / quietN) : 0.0;
    out.finalX = s.x;
    out.finalV = s.v;
    out.survived = n * dt;
}

}  // namespace

// Runs rollouts [begin, end). All arrays hold one struct per rollout.
SIM_API void batch_run(int32_t begin, int32_t end, const double* plants, const double* scenarios,
                       const double* gains, double* results) {
    const Plant* p = reinterpret_cast<const Plant*>(plants);
    const Scenario* s = reinterpret_cast<const Scenario*>(scenarios);
    const Gains* g = reinterpret_cast<const Gains*>(gains);
    Result* r = reinterpret_cast<Result*>(results);
    for (int32_t i = begin; i < end; i++) {
        rollout(p[i], s[i], g[i], r[i], nullptr, 0);
    }
}

SIM_API void batch_trace(const double* plant, const double* scenario, const double* gains,
                         double* result, double* trace, int32_t traceTicks) {
    rollout(*reinterpret_cast<const Plant*>(plant), *reinterpret_cast<const Scenario*>(scenario),
            *reinterpret_cast<const Gains*>(gains), *reinterpret_cast<Result*>(result), trace, traceTicks);
}

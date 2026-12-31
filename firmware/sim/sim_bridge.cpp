// C API around BalanceController so the Python simulator can drive it via
// ctypes. Built with firmware/core/*.cpp into a shared library by build.py.
#include <stdint.h>

#include "../core/balance_controller.h"
#include "../core/config.h"
#include "../core/gain_network.h"
#include "../core/gain_tuner.h"
#include "../core/load_estimator.h"

#if defined(_WIN32)
#define SIM_API extern "C" __declspec(dllexport)
#else
#define SIM_API extern "C" __attribute__((visibility("default")))
#endif

// Holds whatever Python last wrote and records the motor command.
class SimHardware : public RobotHardware {
public:
    ImuData imu = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
    bool imuOk = true;
    EncoderData encoders = {0, 0};
    float leftPwm = 0.0f;
    float rightPwm = 0.0f;

    bool readImu(ImuData& out) override {
        out = imu;
        return imuOk;
    }

    EncoderData readEncoders() override { return encoders; }

    void setMotorPwm(float left, float right) override {
        leftPwm = left;
        rightPwm = right;
    }
};

static SimHardware g_hardware;
static BalanceController g_controller;
static LoadEstimator g_estimator;
static bool g_measuring = false;
static GainTuner g_tuner(1.0f);
static bool g_tuning = false;

struct SimConstants {
    float loopDt;
    float encoderCountsPerRev;
    float wheelRadiusM;
    float maxTiltDeg;
};

SIM_API void sim_get_constants(SimConstants* out) {
    out->loopDt = config::DT;
    out->encoderCountsPerRev = config::ENCODER_COUNTS_PER_REV;
    out->wheelRadiusM = config::WHEEL_RADIUS_M;
    out->maxTiltDeg = config::MAX_TILT_DEG;
}

// Fresh controller with the default gains from config.h.
SIM_API void sim_init(void) {
    g_hardware = SimHardware();
    g_controller = BalanceController();
    g_measuring = false;
    g_tuning = false;
}

// Restart (recalibrate) but keep the current gains.
SIM_API void sim_reset(void) {
    g_hardware = SimHardware();
    g_controller.reset();
    g_measuring = false;
    g_tuning = false;
}

SIM_API void sim_set_imu(float ax, float ay, float az, float gx, float gy, float gz) {
    g_hardware.imu = ImuData{ax, ay, az, gx, gy, gz};
}

// ok = 0 simulates an IMU read failure.
SIM_API void sim_set_imu_ok(int32_t ok) {
    g_hardware.imuOk = (ok != 0);
}

SIM_API void sim_set_encoders(int32_t left, int32_t right) {
    g_hardware.encoders = EncoderData{left, right};
}

static void useTunerGains() {
    g_controller.setAngleGains(g_tuner.gains().angle);
    g_controller.setSpeedGains(g_tuner.gains().speed);
}

static void tune() {
    if (g_controller.state() != ControllerState::Balancing) {
        g_tuner.reset();
        useTunerGains();
    } else {
        const ControllerTelemetry now = g_controller.telemetry();
        if (g_tuner.addSample(now.angleDeg, now.gyroRateDps, now.motorDuty,
                              g_hardware.encoders.leftCounts,
                              g_hardware.encoders.rightCounts)) {
            useTunerGains();
        }
    }
    g_controller.setTargetSpeed(g_tuner.wiggleSpeed());
}

// Let the robot find its own gains from now on.
SIM_API void sim_start_tuning(void) {
    g_tuner.reset();
    useTunerGains();
    g_tuning = true;
}

SIM_API void sim_get_tuner(float* b, float* shake, int32_t* wiggling) {
    *b = g_tuner.b();
    *shake = g_tuner.shake();
    *wiggling = g_tuner.wiggling() ? 1 : 0;
}

SIM_API void sim_step(void) {
    if (g_measuring) {
        g_controller.setTargetSpeed(g_estimator.wiggleSpeed());
    }
    g_controller.step(g_hardware);
    if (g_tuning) {
        tune();
    }
    if (!g_measuring) {
        return;
    }

    const ControllerTelemetry now = g_controller.telemetry();
    if (g_controller.state() != ControllerState::Balancing) {
        g_estimator.reset();  // not started yet, or fell over: begin again
        return;
    }
    g_estimator.addSample(now.angleDeg, now.gyroRateDps, now.motorDuty,
                          g_hardware.encoders.leftCounts, g_hardware.encoders.rightCounts);
    if (g_estimator.done()) {
        g_controller.setTargetSpeed(0.0f);
        g_measuring = false;
    }
}

// Start wiggling to measure (a, b). Takes 3.5 s of balancing.
SIM_API void sim_start_measuring(void) {
    g_estimator.reset();
    g_measuring = true;
}

SIM_API int32_t sim_is_measuring(void) {
    return g_measuring ? 1 : 0;
}

// Returns 0 if there is no usable estimate (yet).
SIM_API int32_t sim_estimate_load(float* a, float* b) {
    return g_estimator.estimate(*a, *b) ? 1 : 0;
}

SIM_API void sim_get_motor_pwm(float* left, float* right) {
    *left = g_hardware.leftPwm;
    *right = g_hardware.rightPwm;
}

SIM_API void sim_get_telemetry(ControllerTelemetry* out) {
    *out = g_controller.telemetry();
}

SIM_API void sim_set_angle_gains(float kp, float ki, float kd) {
    g_controller.setAngleGains(PidGains{kp, ki, kd});
}

SIM_API void sim_set_speed_gains(float kp, float ki, float kd) {
    g_controller.setSpeedGains(PidGains{kp, ki, kd});
}

SIM_API void sim_get_angle_gains(PidGains* out) {
    *out = g_controller.angleGains();
}

SIM_API void sim_get_speed_gains(PidGains* out) {
    *out = g_controller.speedGains();
}

SIM_API void sim_set_filter_alpha(float alpha) {
    g_controller.setFilterAlpha(alpha);
}

SIM_API float sim_get_filter_alpha(void) {
    return g_controller.filterAlpha();
}

SIM_API void sim_set_target_speed(float speedMps) {
    g_controller.setTargetSpeed(speedMps);
}

// The firmware's gain network. Returns 0 if it rejects (a, b).
SIM_API int32_t sim_network_gains(float a, float b, PidGains* angle, PidGains* speed) {
    CascadeGains gains;
    if (!networkGains(a, b, gains)) {
        return 0;
    }
    *angle = gains.angle;
    *speed = gains.speed;
    return 1;
}

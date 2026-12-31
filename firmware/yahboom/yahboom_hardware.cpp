// RobotHardware for the Yahboom STM32F103 balance car (YB-EST01-V2.0), built on
// Yahboom's own drivers, plus the C glue that runs BalanceController.
//
// Board facts, taken from Yahboom's 04.bluetooth_control sample:
//   IMU:      MPU6050 on bit-banged I2C (i2cRead), gyro +/-2000 dps, accel +/-2 g,
//             set up by Yahboom's bsp_init(). Data-ready interrupt on PA12, 200 Hz.
//   Motors:   TIM8, 25 kHz, period 2880. Two PWM inputs per motor, no direction pins:
//             left  forward = CCR2 (PC7), backward = CCR1 (PC6)
//             right forward = CCR3 (PC8), backward = CCR4 (PC9)
//   Encoders: TIM3 = left, TIM4 = right (right counts backwards when rolling forward).
#include <math.h>
#include <new>
#include <stdint.h>

#include "balance_controller.h"
#include "gain_tuner.h"
#include "yahboom_hardware.h"

extern "C" {
#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

// From Yahboom's code (all plain C).
void MPU6050_EXTI_Init(void);
int i2cRead(uint8_t addr, uint8_t reg, uint8_t len, uint8_t* buf);
extern float battery;          // volts, updated every 1.5 s by monitor_task()
extern unsigned char Stop_Flag;  // 1 until KEY1 is pressed
extern float Angle_Balance;    // shown on the OLED by main()

// RobotHardware has pure virtual functions; MicroLIB may not provide this.
void __cxa_pure_virtual(void) {
    while (1) {
    }
}
}

namespace {

// ---- IMU ----
constexpr uint8_t MPU_ADDR = 0x68;  // 7-bit; i2cRead shifts it
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr float ACCEL_LSB_PER_G = 16384.0f;  // +/-2 g
constexpr float GYRO_LSB_PER_DPS = 16.4f;    // +/-2000 dps

// Chip axes -> robot axes (X forward, Y left, Z up), matching Yahboom's
// "Pitch = atan2(-accelY, accelZ), pitch rate = -gyroX".
// VERIFY on the OLED: leaning forward must read a positive angle.
constexpr int FORWARD_AXIS = 1;  // chip Y
constexpr float FORWARD_SIGN = 1.0f;
constexpr int LEFT_AXIS = 0;  // chip X
constexpr float LEFT_SIGN = -1.0f;
constexpr int UP_AXIS = 2;  // chip Z
constexpr float UP_SIGN = 1.0f;

// ---- Motors ----
// Yahboom adds 1300 counts to any nonzero command to get past the motor
// deadband (their MOTOR_IGNORE_PULSE) and clamps at 2600 (period is 2880).
// Duty 0..1 maps onto PWM_DEADBAND..PWM_MAX.
constexpr float PWM_DEADBAND = 1400.0f;  // measured with tests/motor_test.c: wheels start at 1370-1420
constexpr float PWM_MAX = 2600.0f;

// ---- Safety (on top of the controller's own pitch cutoff) ----
constexpr float MAX_ROLL_DEG = 40.0f;  // lying on its side
constexpr float MIN_BATTERY_V = 9.6f;

constexpr float DEG_PER_RAD = 57.2957795f;

int16_t bigEndianToInt16(const uint8_t* bytes) {
    return static_cast<int16_t>((bytes[0] << 8) | bytes[1]);
}

// Signed duty (-1..1) to compare counts for the two inputs of one motor.
void dutyToCounts(float duty, uint16_t& forwardCounts, uint16_t& backwardCounts) {
    float magnitude = duty >= 0.0f ? duty : -duty;
    if (magnitude > 1.0f) {
        magnitude = 1.0f;
    }
    uint16_t counts = 0;
    if (magnitude > 0.001f) {
        counts = static_cast<uint16_t>(PWM_DEADBAND + magnitude * (PWM_MAX - PWM_DEADBAND));
    }
    forwardCounts = duty >= 0.0f ? counts : 0;
    backwardCounts = duty >= 0.0f ? 0 : counts;
}

class YahboomHardware : public RobotHardware {
public:
    YahboomHardware()
        : leftTotal_(0),
          rightTotal_(0),
          lastLeftRaw_(static_cast<uint16_t>(TIM3->CNT)),
          lastRightRaw_(static_cast<uint16_t>(TIM4->CNT)),
          rollDeg_(0.0f) {}

    bool readImu(ImuData& out) override {
        // One burst: accel XYZ, temperature, gyro XYZ (same sample).
        uint8_t raw[14];
        if (i2cRead(MPU_ADDR, REG_ACCEL_XOUT_H, sizeof(raw), raw) != 0) {
            return false;
        }

        float accel[3];
        float gyro[3];
        for (int i = 0; i < 3; i++) {
            accel[i] = bigEndianToInt16(&raw[i * 2]) / ACCEL_LSB_PER_G;
            gyro[i] = bigEndianToInt16(&raw[8 + i * 2]) / GYRO_LSB_PER_DPS;
        }

        out.accelX_g = FORWARD_SIGN * accel[FORWARD_AXIS];
        out.accelY_g = LEFT_SIGN * accel[LEFT_AXIS];
        out.accelZ_g = UP_SIGN * accel[UP_AXIS];
        out.gyroX_dps = FORWARD_SIGN * gyro[FORWARD_AXIS];
        out.gyroY_dps = LEFT_SIGN * gyro[LEFT_AXIS];
        out.gyroZ_dps = UP_SIGN * gyro[UP_AXIS];

        rollDeg_ = atan2f(out.accelY_g, out.accelZ_g) * DEG_PER_RAD;
        return true;
    }

    EncoderData readEncoders() override {
        // 16-bit counters wrap; the int16_t difference stays correct.
        const uint16_t leftRaw = static_cast<uint16_t>(TIM3->CNT);
        const uint16_t rightRaw = static_cast<uint16_t>(TIM4->CNT);
        const int16_t leftDelta = static_cast<int16_t>(leftRaw - lastLeftRaw_);
        const int16_t rightDelta = static_cast<int16_t>(rightRaw - lastRightRaw_);
        lastLeftRaw_ = leftRaw;
        lastRightRaw_ = rightRaw;

        leftTotal_ += leftDelta;
        rightTotal_ -= rightDelta;  // right encoder counts backwards
        return EncoderData{leftTotal_, rightTotal_};
    }

    // What readEncoders() returned last time, without reading again.
    EncoderData lastEncoders() const { return EncoderData{leftTotal_, rightTotal_}; }

    void setMotorPwm(float left, float right) override {
        if (fabsf(rollDeg_) > MAX_ROLL_DEG || battery < MIN_BATTERY_V) {
            left = 0.0f;
            right = 0.0f;
        }
        uint16_t forward;
        uint16_t backward;

        dutyToCounts(left, forward, backward);
        TIM8->CCR2 = forward;
        TIM8->CCR1 = backward;

        dutyToCounts(right, forward, backward);
        TIM8->CCR3 = forward;
        TIM8->CCR4 = backward;
    }

private:
    int32_t leftTotal_;
    int32_t rightTotal_;
    uint16_t lastLeftRaw_;
    uint16_t lastRightRaw_;
    float rollDeg_;
};

// Built with placement new in balance_init() rather than as globals, so this
// doesn't depend on the C library running C++ static constructors.
alignas(YahboomHardware) unsigned char g_hardwareStorage[sizeof(YahboomHardware)];
alignas(BalanceController) unsigned char g_controllerStorage[sizeof(BalanceController)];
YahboomHardware* g_hardware = nullptr;
BalanceController* g_controller = nullptr;
alignas(GainTuner) unsigned char g_tunerStorage[sizeof(GainTuner)];
GainTuner* g_tuner = nullptr;

// ---- Samples on their way from control_task() to tuner_task() ----
struct TickSample {
    bool first;  // the first one since it started balancing
    float tiltDeg;
    float tiltRateDps;
    float duty;
    int32_t leftCounts;
    int32_t rightCounts;
};
constexpr UBaseType_t QUEUE_LENGTH = 32;  // 0.16 s
uint8_t g_queueStorage[QUEUE_LENGTH * sizeof(TickSample)];
StaticQueue_t g_queueMemory;
QueueHandle_t g_samples = nullptr;

TaskHandle_t g_controlTask = nullptr;

// No IMU signal for this long means it is broken: it should come every 5 ms.
constexpr TickType_t IMU_TIMEOUT = pdMS_TO_TICKS(20);

// On the real robot the wiggle measures b a bit too close to 0: about -170 for the bare
// robot, but the gains for -189 are the ones that worked best.
constexpr float B_CORRECTION = 1.0f;

}  // namespace

// Readable in the debugger and easy to print later.
ControllerTelemetry g_telemetry;

extern "C" void balance_init(void) {
    g_hardware = new (g_hardwareStorage) YahboomHardware();
    g_controller = new (g_controllerStorage) BalanceController();
    g_tuner = new (g_tunerStorage) GainTuner(B_CORRECTION);
    g_samples = xQueueCreateStatic(QUEUE_LENGTH, sizeof(TickSample), g_queueStorage,
                                   &g_queueMemory);
    motors_off();
}

extern "C" void motors_off(void) {
    TIM8->CCR1 = 0;
    TIM8->CCR2 = 0;
    TIM8->CCR3 = 0;
    TIM8->CCR4 = 0;
}

// ---- Balancing ----

extern "C" void balance_tick(void) {
    BaseType_t switchNow = pdFALSE;
    vTaskNotifyGiveFromISR(g_controlTask, &switchNow);
    portYIELD_FROM_ISR(switchNow);  // go straight to control_task(), not back to the old task
}

// One control step, and its numbers for the tuner.
static void controlStep() {
    static bool wasBalancing = false;

    g_controller->step(*g_hardware);
    g_telemetry = g_controller->telemetry();
    Angle_Balance = g_telemetry.angleDeg;

    if (g_controller->state() != ControllerState::Balancing) {
        wasBalancing = false;
        return;
    }
    const EncoderData counts = g_hardware->lastEncoders();
    const TickSample sample = {!wasBalancing, g_telemetry.angleDeg, g_telemetry.gyroRateDps,
                               g_telemetry.motorDuty, counts.leftCounts, counts.rightCounts};
    wasBalancing = true;
    // 0 = don't wait if the queue is full. Balancing is more important than tuning.
    xQueueSend(g_samples, &sample, 0);
}

extern "C" void control_task(void*) {
    g_controlTask = xTaskGetCurrentTaskHandle();
    MPU6050_EXTI_Init();  // from here on the IMU calls balance_tick() every 5 ms

    while (true) {
        const uint32_t imuSignals = ulTaskNotifyTake(pdTRUE, IMU_TIMEOUT);

        // Motors stay off until KEY1. The controller starts calibrating on the
        // first tick after that, so hold the robot still and upright when you
        // press it: ~1 s gyro calibration, then 0.5 s within 5 deg arms it.
        if (imuSignals == 0 || Stop_Flag) {
            motors_off();
        } else {
            controlStep();
        }
    }
}

// ---- Tuning ----

// Give the tuner's gains to the controller. control_task() can't run inside the critical
// section, so step() never sees half old and half new gains.
static void useTunerGains() {
    const CascadeGains gains = g_tuner->gains();
    taskENTER_CRITICAL();
    g_controller->setAngleGains(gains.angle);
    g_controller->setSpeedGains(gains.speed);
    taskEXIT_CRITICAL();
}

extern "C" void tuner_task(void*) {
    useTunerGains();

    while (true) {
        TickSample sample;
        xQueueReceive(g_samples, &sample, portMAX_DELAY);  // sleeps until there is one

        if (sample.first) {
            g_tuner->reset();
            useTunerGains();
        }
        if (g_tuner->addSample(sample.tiltDeg, sample.tiltRateDps, sample.duty,
                               sample.leftCounts, sample.rightCounts)) {
            useTunerGains();
        }
        g_controller->setTargetSpeed(g_tuner->wiggleSpeed());
    }
}

extern "C" int tuner_status(float* b, float* shake, float* sway) {
    *b = g_tuner->b();
    *shake = g_tuner->shake();
    *sway = g_tuner->sway();
    return g_tuner->wiggling() ? 0 : 1;
}

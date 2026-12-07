// RobotHardware for the STM32 board: MPU6050 over I2C, timer encoders,
// TB6612 motor driver.
#pragma once

#include <stdint.h>

#include "../core/robot_hardware.h"

class Stm32Hardware : public RobotHardware {
public:
    // Call after the CubeMX MX_*_Init() functions. Returns false if the IMU
    // doesn't respond.
    bool init();

    bool readImu(ImuData& out) override;
    EncoderData readEncoders() override;
    void setMotorPwm(float left, float right) override;

private:
    // 32-bit totals extended from the 16-bit timer counters.
    int32_t leftTotal_ = 0;
    int32_t rightTotal_ = 0;
    uint16_t lastLeftRaw_ = 0;
    uint16_t lastRightRaw_ = 0;
};

// Board wiring for the Yahboom STM32F103 balance car.
// TODO: none of this is verified against the Yahboom schematic yet. Check
// each TODO against the kit's schematic and sample code.
#pragma once

#include <stdint.h>

#include "main.h"  // CubeMX: HAL + pin labels

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

// ---- IMU (MPU6050) ----
// TODO: confirm hardware I2C. Some boards use bit-banged I2C on other pins.
#define IMU_I2C_HANDLE (&hi2c1)
constexpr uint16_t IMU_I2C_ADDRESS = 0x68 << 1;  // HAL takes the shifted address

// Chip axis (0 = X, 1 = Y, 2 = Z) and sign for robot forward / left / up.
// TODO: verify that leaning forward reads a positive tilt.
constexpr int IMU_FORWARD_AXIS = 0;
constexpr float IMU_FORWARD_SIGN = 1.0f;
constexpr int IMU_LEFT_AXIS = 1;
constexpr float IMU_LEFT_SIGN = 1.0f;
constexpr int IMU_UP_AXIS = 2;
constexpr float IMU_UP_SIGN = 1.0f;

// ---- Motors (TB6612FNG) ----
// PWM sets power; IN1/IN2 set direction. CubeMX pin labels: AIN1, AIN2, BIN1, BIN2.
// TODO: confirm timer, channels and pins.
#define MOTOR_PWM_TIMER (&htim1)
#define LEFT_PWM_CHANNEL TIM_CHANNEL_1
#define RIGHT_PWM_CHANNEL TIM_CHANNEL_4

#define LEFT_IN1_PORT AIN1_GPIO_Port
#define LEFT_IN1_PIN AIN1_Pin
#define LEFT_IN2_PORT AIN2_GPIO_Port
#define LEFT_IN2_PIN AIN2_Pin
#define RIGHT_IN1_PORT BIN1_GPIO_Port
#define RIGHT_IN1_PIN BIN1_Pin
#define RIGHT_IN2_PORT BIN2_GPIO_Port
#define RIGHT_IN2_PIN BIN2_Pin

// Motors face opposite ways. TODO: verify +duty rolls each wheel forward.
constexpr float LEFT_MOTOR_SIGN = 1.0f;
constexpr float RIGHT_MOTOR_SIGN = -1.0f;

// Minimum duty that overcomes static friction (measure on the robot).
constexpr float MOTOR_DEADBAND_DUTY = 0.0f;

// ---- Encoders (timers in encoder mode) ----
// TODO: confirm timers.
#define LEFT_ENCODER_TIMER (&htim2)
#define RIGHT_ENCODER_TIMER (&htim4)

// Flip if rolling forward by hand makes the count decrease.
constexpr int32_t LEFT_ENCODER_SIGN = 1;
constexpr int32_t RIGHT_ENCODER_SIGN = -1;

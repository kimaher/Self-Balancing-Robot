#include "stm32_hardware.h"

#include "board_config.h"

namespace {

// MPU6050 registers
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;

constexpr float ACCEL_LSB_PER_G = 16384.0f;  // +/-2 g
constexpr float GYRO_LSB_PER_DPS = 65.5f;    // +/-500 deg/s

constexpr uint32_t I2C_TIMEOUT_MS = 2;  // keep well inside the 5 ms tick

bool imuWrite(uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(IMU_I2C_HANDLE, IMU_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1, I2C_TIMEOUT_MS) == HAL_OK;
}

int16_t bigEndianToInt16(const uint8_t* bytes) {
    return static_cast<int16_t>((bytes[0] << 8) | bytes[1]);
}

// Drive one TB6612 channel with a sign-corrected duty in -1..1.
void driveMotor(float duty, uint32_t pwmChannel, GPIO_TypeDef* in1Port, uint16_t in1Pin,
                GPIO_TypeDef* in2Port, uint16_t in2Pin) {
    const bool forward = (duty >= 0.0f);
    float magnitude = forward ? duty : -duty;

    if (magnitude > 0.001f) {
        magnitude = MOTOR_DEADBAND_DUTY + magnitude * (1.0f - MOTOR_DEADBAND_DUTY);
    }
    if (magnitude > 1.0f) {
        magnitude = 1.0f;
    }

    HAL_GPIO_WritePin(in1Port, in1Pin, forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2Port, in2Pin, forward ? GPIO_PIN_RESET : GPIO_PIN_SET);

    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(MOTOR_PWM_TIMER);
    const uint32_t compare = static_cast<uint32_t>(magnitude * static_cast<float>(period));
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIMER, pwmChannel, compare);
}

}  // namespace

bool Stm32Hardware::init() {
    if (HAL_I2C_IsDeviceReady(IMU_I2C_HANDLE, IMU_I2C_ADDRESS, 3, 10) != HAL_OK) {
        return false;
    }

    bool ok = true;
    ok = ok && imuWrite(REG_PWR_MGMT_1, 0x01);    // wake, gyro X clock
    ok = ok && imuWrite(REG_SMPLRT_DIV, 0x00);    // 1 kHz sample rate
    ok = ok && imuWrite(REG_CONFIG, 0x03);        // ~44 Hz DLPF against motor vibration
    ok = ok && imuWrite(REG_GYRO_CONFIG, 0x08);   // +/-500 deg/s
    ok = ok && imuWrite(REG_ACCEL_CONFIG, 0x00);  // +/-2 g
    if (!ok) {
        return false;
    }

    HAL_TIM_Encoder_Start(LEFT_ENCODER_TIMER, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(RIGHT_ENCODER_TIMER, TIM_CHANNEL_ALL);
    lastLeftRaw_ = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(LEFT_ENCODER_TIMER));
    lastRightRaw_ = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(RIGHT_ENCODER_TIMER));

    setMotorPwm(0.0f, 0.0f);
    HAL_TIM_PWM_Start(MOTOR_PWM_TIMER, LEFT_PWM_CHANNEL);
    HAL_TIM_PWM_Start(MOTOR_PWM_TIMER, RIGHT_PWM_CHANNEL);

    // TODO: if TB6612 STBY is on a GPIO, drive it high here.
    return true;
}

bool Stm32Hardware::readImu(ImuData& out) {
    // One burst read: accel XYZ, temperature, gyro XYZ (14 bytes, same sample).
    uint8_t raw[14];
    if (HAL_I2C_Mem_Read(IMU_I2C_HANDLE, IMU_I2C_ADDRESS, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                         raw, sizeof(raw), I2C_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    float accel[3];
    float gyro[3];
    for (int i = 0; i < 3; i++) {
        accel[i] = bigEndianToInt16(&raw[i * 2]) / ACCEL_LSB_PER_G;
        gyro[i] = bigEndianToInt16(&raw[8 + i * 2]) / GYRO_LSB_PER_DPS;
    }

    // Chip axes -> robot axes.
    out.accelX_g = IMU_FORWARD_SIGN * accel[IMU_FORWARD_AXIS];
    out.accelY_g = IMU_LEFT_SIGN * accel[IMU_LEFT_AXIS];
    out.accelZ_g = IMU_UP_SIGN * accel[IMU_UP_AXIS];
    out.gyroX_dps = IMU_FORWARD_SIGN * gyro[IMU_FORWARD_AXIS];
    out.gyroY_dps = IMU_LEFT_SIGN * gyro[IMU_LEFT_AXIS];
    out.gyroZ_dps = IMU_UP_SIGN * gyro[IMU_UP_AXIS];
    return true;
}

EncoderData Stm32Hardware::readEncoders() {
    // The 16-bit counters wrap; the int16_t difference is still correct as long
    // as a wheel moves < 32767 counts per read (~37 per tick at full speed).
    const uint16_t leftRaw = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(LEFT_ENCODER_TIMER));
    const uint16_t rightRaw = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(RIGHT_ENCODER_TIMER));

    const int16_t leftDelta = static_cast<int16_t>(leftRaw - lastLeftRaw_);
    const int16_t rightDelta = static_cast<int16_t>(rightRaw - lastRightRaw_);
    lastLeftRaw_ = leftRaw;
    lastRightRaw_ = rightRaw;

    leftTotal_ += LEFT_ENCODER_SIGN * leftDelta;
    rightTotal_ += RIGHT_ENCODER_SIGN * rightDelta;
    return EncoderData{leftTotal_, rightTotal_};
}

void Stm32Hardware::setMotorPwm(float left, float right) {
    driveMotor(LEFT_MOTOR_SIGN * left, LEFT_PWM_CHANNEL, LEFT_IN1_PORT, LEFT_IN1_PIN,
               LEFT_IN2_PORT, LEFT_IN2_PIN);
    driveMotor(RIGHT_MOTOR_SIGN * right, RIGHT_PWM_CHANNEL, RIGHT_IN1_PORT, RIGHT_IN1_PIN,
               RIGHT_IN2_PORT, RIGHT_IN2_PIN);
}

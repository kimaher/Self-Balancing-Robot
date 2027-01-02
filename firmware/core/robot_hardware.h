// Hardware interface used by the controller. Implemented by YahboomHardware
// (yahboom_hardware.cpp), SimHardware (sim_bridge.cpp) and RolloutHardware (batch_sim.cpp).
//
// Axis convention (implementations remap their sensors to match):
//   X forward, Y left, Z up. Pitch is positive leaning forward, so
//   pitch = atan2(-accelX, accelZ) and gyroY > 0 while tipping forward.
//   Positive encoder counts and motor duty mean the wheel rolls forward.
#pragma once

#include <stdint.h>

struct ImuData {
    float accelX_g;
    float accelY_g;
    float accelZ_g;
    float gyroX_dps;
    float gyroY_dps;  // pitch rate
    float gyroZ_dps;
};

// Running count totals since power-up.
struct EncoderData {
    int32_t leftCounts;
    int32_t rightCounts;
};

class RobotHardware {
public:
    // Returns false on a read failure (e.g. I2C error).
    virtual bool readImu(ImuData& out) = 0;
    virtual EncoderData readEncoders() = 0;
    // Duty in -1..1, positive = forward.
    virtual void setMotorPwm(float left, float right) = 0;

protected:
    ~RobotHardware() {}  // you can use hardware through this class but you cannot delete it through this class.
};

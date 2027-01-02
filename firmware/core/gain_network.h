// Small neural network (2 -> 8 -> 4, 60 weights) that picks the cascade gains
// for the current payload. Trained by simulator/train_gain_network.py.
//
// Input: (a, b) of  theta_ddot ~= a * theta + b * duty  near standstill, in
//   a [rad/s^2 per rad]   > 0, robot alone ~= 78
//   b [rad/s^2 per duty]  < 0, robot alone ~= -195 (+duty tips it backwards)
// Only b is measured. gain_tuner.cpp works out the a that usually goes with it.
//
// Cost: 60 multiply-adds and 12 tanhf, no heap, ~280 bytes of const data.
// Fine in software floating point, but call it from the main loop, not the interrupt.
//
// Compute the gains in the main loop, then copy them into the controller with the
// balance interrupt off, so it never sees mixed gains (see yahboom_hardware.cpp):
//     CascadeGains g;
//     if (networkGains(a, b, g)) {
//         NVIC_DisableIRQ(EXTI15_10_IRQn);
//         controller.setAngleGains(g.angle);
//         controller.setSpeedGains(g.speed);
//         NVIC_EnableIRQ(EXTI15_10_IRQn);
//     }
#pragma once

#include "pid.h"

struct CascadeGains {
    PidGains angle;
    PidGains speed;
};

// Returns false and leaves `out` alone if (a, b) is NaN or has an impossible
// sign. Otherwise (a, b) is clamped to the trained range, and the gains
// always stay within the limits in gain_network_weights.h.
bool networkGains(float a, float b, CascadeGains& out);

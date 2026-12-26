// Small neural network (2 -> 8 -> 4, 60 weights) that picks the cascade gains
// for the current payload. Trained by simulator/train_gain_network.py.
//
// Input: (a, b) of  theta_ddot ~= a * theta + b * duty  near standstill, in
//   a [rad/s^2 per rad]   > 0, robot alone ~= 239
//   b [rad/s^2 per duty]  < 0, robot alone ~= -1246 (+duty tips it backwards)
// If the estimator works in degrees, a is unchanged and b must be * pi/180.
//
// Cost: 60 multiply-adds and 12 tanhf, no heap, ~280 bytes of const data.
// Fine in software floating point at 10 Hz in a low-priority task.
//
// Threading: compute here in the slow task, then copy the result into the
// controller with the control tick locked out, so it never sees mixed gains:
//     CascadeGains g;
//     if (networkGains(a, b, g)) {
//         taskENTER_CRITICAL();           // or mask the 200 Hz interrupt
//         controller.setAngleGains(g.angle);
//         controller.setSpeedGains(g.speed);
//         taskEXIT_CRITICAL();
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

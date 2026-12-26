#include "gain_network.h"

#include <math.h>

#include "gain_network_weights.h"

using namespace gain_network_weights;

bool networkGains(float a, float b, CascadeGains& out) {
    // Written so that NaN fails the test.
    if (!(a > 0.0f && b < 0.0f)) {
        return false;
    }

    const float input[INPUTS] = {a, b};
    float x[INPUTS];
    for (int i = 0; i < INPUTS; i++) {
        x[i] = (input[i] - INPUT_CENTER[i]) / INPUT_HALF_RANGE[i];
        if (x[i] > 1.0f) {
            x[i] = 1.0f;
        } else if (x[i] < -1.0f) {
            x[i] = -1.0f;
        }
    }

    float hidden[HIDDEN];
    for (int h = 0; h < HIDDEN; h++) {
        float sum = B1[h];
        for (int i = 0; i < INPUTS; i++) {
            sum += W1[h][i] * x[i];
        }
        hidden[h] = tanhf(sum);
    }

    float gain[OUTPUTS];
    for (int o = 0; o < OUTPUTS; o++) {
        float sum = B2[o];
        for (int h = 0; h < HIDDEN; h++) {
            sum += W2[o][h] * hidden[h];
        }
        gain[o] = GAIN_LOW[o] + (GAIN_HIGH[o] - GAIN_LOW[o]) * 0.5f * (1.0f + tanhf(sum));
    }

    out.angle = PidGains{gain[0], 0.0f, gain[1]};
    out.speed = PidGains{gain[2], gain[3], 0.0f};
    return true;
}

#include "mixer.h"
#include "vec3.h"

void mixer_quad_x(float thr, float roll, float pitch, float yaw, float out[4]) {
    float m[4];
    m[0] = thr - roll - pitch - yaw;
    m[1] = thr - roll + pitch + yaw;
    m[2] = thr + roll + pitch - yaw;
    m[3] = thr + roll - pitch + yaw;

    float mx = m[0], mn = m[0];
    for (int i = 1; i < 4; i++) {
        if (m[i] > mx) mx = m[i];
        if (m[i] < mn) mn = m[i];
    }

    /* 1) not enough range: shrink attitude authority around the throttle */
    float range = mx - mn;
    if (range > 1.0f) {
        float s = 1.0f / range;
        mx = mn = thr;
        for (int i = 0; i < 4; i++) {
            m[i] = thr + (m[i] - thr) * s;
            if (m[i] > mx) mx = m[i];
            if (m[i] < mn) mn = m[i];
        }
    }

    /* 2) the range fits, but it may stick out of [0,1]: shift everything */
    float shift = 0.0f;
    if (mx > 1.0f)      shift = 1.0f - mx;
    else if (mn < 0.0f) shift = -mn;

    for (int i = 0; i < 4; i++) out[i] = clampf(m[i] + shift, 0.0f, 1.0f);
}

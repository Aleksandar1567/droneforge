#include "filter.h"

void lpf_init(Lpf *f, float cutoff_hz, float sample_hz) {
    float dt = 1.0f / sample_hz;
    float rc = 1.0f / (2.0f * PI_F * cutoff_hz);
    f->alpha = dt / (rc + dt);
    f->y = 0.0f;
    f->init = 0;
}

float lpf_update(Lpf *f, float x) {
    if (!f->init) {
        f->y = x;
        f->init = 1;
    } else {
        f->y += f->alpha * (x - f->y);
    }
    return f->y;
}

void accel_to_roll_pitch(Vec3 a, float *roll, float *pitch) {
    *roll = atan2f(a.y, a.z);
    *pitch = atan2f(-a.x, sqrtf(a.y * a.y + a.z * a.z));
}

void comp_init(CompFilter *c, float k) {
    c->k = k;
    c->roll = 0.0f;
    c->pitch = 0.0f;
    c->init = 0;
}

void comp_update(CompFilter *c, Vec3 gyro, Vec3 accel, float dt) {
    float ar, ap;
    accel_to_roll_pitch(accel, &ar, &ap);
    if (!c->init) {
        c->roll = ar;
        c->pitch = ap;
        c->init = 1;
        return;
    }
    c->roll  = c->k * (c->roll  + gyro.x * dt) + (1.0f - c->k) * ar;
    c->pitch = c->k * (c->pitch + gyro.y * dt) + (1.0f - c->k) * ap;
}

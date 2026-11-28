#include "pid.h"
#include "vec3.h"

void pid_init(Pid *p, float kp, float ki, float kd, float out_min, float out_max) {
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->out_min = out_min;
    p->out_max = out_max;
    pid_reset(p);
}

void pid_reset(Pid *p) {
    p->integral = 0.0f;
    p->prev_meas = 0.0f;
    p->last_out = 0.0f;
    p->has_prev = 0;
}

float pid_update(Pid *p, float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) return p->last_out;

    float err = setpoint - measurement;

    float d = 0.0f;
    if (p->has_prev) d = -p->kd * (measurement - p->prev_meas) / dt;
    p->prev_meas = measurement;
    p->has_prev = 1;

    /* conditional integration: do not wind up while the output is saturated
     * (unless the error is pulling the integral back out of saturation) */
    float i_new = p->integral + p->ki * err * dt;
    float out_try = p->kp * err + i_new + d;
    int pushes_deeper = (out_try > p->out_max && err > 0.0f) || (out_try < p->out_min && err < 0.0f);
    if (!pushes_deeper) p->integral = clampf(i_new, p->out_min, p->out_max);

    p->last_out = clampf(p->kp * err + p->integral + d, p->out_min, p->out_max);
    return p->last_out;
}

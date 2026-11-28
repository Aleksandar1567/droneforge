#ifndef PID_H
#define PID_H

/*
 * PID regulator:
 *  - derivative on MEASUREMENT (no "derivative kick" when setpoint jumps)
 *  - integral term is stored already multiplied by ki (so gains can change at runtime)
 *  - anti-windup: conditional integration (frozen while saturated) + clamp to [out_min, out_max]
 */
typedef struct {
    float kp, ki, kd;
    float out_min, out_max;
    float integral;
    float prev_meas;
    float last_out;
    int   has_prev;
} Pid;

void  pid_init(Pid *p, float kp, float ki, float kd, float out_min, float out_max);
void  pid_reset(Pid *p);
float pid_update(Pid *p, float setpoint, float measurement, float dt);

#endif

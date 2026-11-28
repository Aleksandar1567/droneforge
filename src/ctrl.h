#ifndef CTRL_H
#define CTRL_H

#include "vec3.h"
#include "pid.h"
#include "filter.h"
#include "sim.h"

typedef struct {
    CompFilter cf;
    float      yaw;      /* integrated from gyro (no magnetometer) */
    Vec3       gyro;     /* last gyro sample (rad/s) */
} Estimator;

void est_init(Estimator *e);
void est_update(Estimator *e, Vec3 gyro, Vec3 accel, float dt);

typedef struct { float x, y, z, yaw; } Setpoint;

/*
 * Cascade:
 *   position P -> velocity setpoint -> velocity PI -> desired tilt -> angle P -> rate setpoint
 *     -> rate PI -> torque cmd -> mixer
 *   altitude P -> climb-rate setpoint -> climb-rate PI -> throttle delta (+ hover feed-forward, tilt compensation)
 * Position/velocity are taken from the simulator ("perfect GPS"); attitude from the estimator.
 * Disarmed (motors 0, integrators reset) while the setpoint is on the ground and the craft is down.
 */
typedef struct {
    Pid pos_x, pos_y, alt;          /* P only: position error -> velocity setpoint */
    Pid vel_x, vel_y, vel_z;        /* velocity -> tilt (x,y) / throttle delta (z) */
    Pid ang_roll, ang_pitch, ang_yaw;
    Pid rate_roll, rate_pitch, rate_yaw;
    float hover_thr;
    Estimator est;
} Controller;

void ctrl_init(Controller *c, const QuadParams *p);
void ctrl_update(Controller *c, const Setpoint *sp, Vec3 pos, Vec3 vel, Vec3 gyro, Vec3 accel,
                 float dt, float motors[4]);

#endif

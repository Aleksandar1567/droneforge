#include "ctrl.h"
#include "mixer.h"

void est_init(Estimator *e) {
    comp_init(&e->cf, 0.98f);
    e->yaw = 0.0f;
    e->gyro = v3(0, 0, 0);
}

void est_update(Estimator *e, Vec3 gyro, Vec3 accel, float dt) {
    comp_update(&e->cf, gyro, accel, dt);
    e->yaw += gyro.z * dt;
    e->gyro = gyro;
}

void ctrl_init(Controller *c, const QuadParams *p) {
    const float tilt_max = 0.35f;
    pid_init(&c->pos_x, 0.80f, 0, 0, -3.0f, 3.0f);                    /* output: m/s */
    pid_init(&c->pos_y, 0.80f, 0, 0, -3.0f, 3.0f);
    pid_init(&c->alt,   1.00f, 0, 0, -2.0f, 2.0f);
    pid_init(&c->vel_x, 0.20f, 0.05f, 0, -tilt_max, tilt_max);        /* output: tilt in rad (accel / g) */
    pid_init(&c->vel_y, 0.20f, 0.05f, 0, -tilt_max, tilt_max);
    pid_init(&c->vel_z, 0.10f, 0.05f, 0, -0.30f, 0.30f);              /* output: throttle delta */

    pid_init(&c->ang_roll,  5.0f, 0.0f, 0.0f, -3.0f, 3.0f);           /* output: rad/s */
    pid_init(&c->ang_pitch, 5.0f, 0.0f, 0.0f, -3.0f, 3.0f);
    pid_init(&c->ang_yaw,   2.0f, 0.0f, 0.0f, -1.0f, 1.0f);

    pid_init(&c->rate_roll,  0.05f, 0.05f, 0.0f, -0.30f, 0.30f);     /* output: normalized torque */
    pid_init(&c->rate_pitch, 0.05f, 0.05f, 0.0f, -0.30f, 0.30f);
    pid_init(&c->rate_yaw,   0.10f, 0.10f, 0.0f, -0.30f, 0.30f);

    c->hover_thr = sim_hover_throttle(p);
    est_init(&c->est);
}

static void ctrl_reset(Controller *c) {
    Pid *all[] = { &c->pos_x, &c->pos_y, &c->alt, &c->vel_x, &c->vel_y, &c->vel_z,
                   &c->ang_roll, &c->ang_pitch, &c->ang_yaw,
                   &c->rate_roll, &c->rate_pitch, &c->rate_yaw };
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) pid_reset(all[i]);
}

void ctrl_update(Controller *c, const Setpoint *sp, Vec3 pos, Vec3 vel, Vec3 gyro, Vec3 accel,
                 float dt, float motors[4]) {
    est_update(&c->est, gyro, accel, dt);
    float roll = c->est.cf.roll, pitch = c->est.cf.pitch, yaw = c->est.yaw;

    /* "disarmed": on the ground and not asked to fly */
    if (sp->z <= 0.0f && pos.z < 0.15f) {
        ctrl_reset(c);
        for (int i = 0; i < 4; i++) motors[i] = 0.0f;
        return;
    }

    /* position -> velocity -> tilt (world frame), then rotate by yaw into the body frame */
    float vx_sp = pid_update(&c->pos_x, sp->x, pos.x, dt);
    float vy_sp = pid_update(&c->pos_y, sp->y, pos.y, dt);
    float ux = pid_update(&c->vel_x, vx_sp, vel.x, dt);
    float uy = pid_update(&c->vel_y, vy_sp, vel.y, dt);
    float cy = cosf(yaw), sy = sinf(yaw);
    float pitch_sp =  cy * ux + sy * uy;
    float roll_sp  =  sy * ux - cy * uy;

    /* angle -> rate -> torque */
    float rr_sp = pid_update(&c->ang_roll,  roll_sp,  roll,  dt);
    float pr_sp = pid_update(&c->ang_pitch, pitch_sp, pitch, dt);
    float yr_sp = pid_update(&c->ang_yaw,   sp->yaw,  yaw,   dt);

    float tr = pid_update(&c->rate_roll,  rr_sp, c->est.gyro.x, dt);
    float tp = pid_update(&c->rate_pitch, pr_sp, c->est.gyro.y, dt);
    float ty = pid_update(&c->rate_yaw,   yr_sp, c->est.gyro.z, dt);

    /* altitude -> climb rate -> throttle, with tilt compensation */
    float vz_sp = pid_update(&c->alt, sp->z, pos.z, dt);
    float thr = c->hover_thr + pid_update(&c->vel_z, vz_sp, vel.z, dt);
    float tilt = cosf(roll) * cosf(pitch);
    thr /= clampf(tilt, 0.5f, 1.0f);

    mixer_quad_x(clampf(thr, 0.0f, 1.0f), tr, tp, ty, motors);
}

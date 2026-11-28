/*
 * droneforge demo: simulated mission (take-off -> square -> landing).
 *   ./droneforge [seconds] > flight.csv     CSV on stdout, summary on stderr
 */
#include <stdio.h>
#include <stdlib.h>

#include "ctrl.h"
#include "sim.h"

typedef struct { float x, y, z, yaw, hold_s; } Waypoint;

static const Waypoint mission[] = {
    { 0, 0, 5, 0.0f, 4 },    /* take off */
    { 6, 0, 5, 0.0f, 3 },
    { 6, 6, 8, 0.0f, 3 },
    { 0, 6, 8, 1.0f, 3 },    /* also turns the nose */
    { 0, 0, 5, 0.0f, 3 },
    { 0, 0, 0, 0.0f, 3 },    /* land */
};
#define N_WP (int)(sizeof mission / sizeof mission[0])

/* trajectory generator: move the setpoint towards the target at limited speed */
static float approach(float cur, float target, float max_step) {
    float d = target - cur;
    return d > max_step ? cur + max_step : (d < -max_step ? cur - max_step : target);
}

int main(int argc, char **argv) {
    float t_end = argc > 1 ? (float)atof(argv[1]) : 40.0f;
    const float dt = 0.001f;

    Sim sim;
    sim_init(&sim, 12345u);
    sim.gyro_noise = 0.01f;
    sim.accel_noise = 0.005f;
    sim.gyro_bias = v3(0.01f, -0.01f, 0.005f);

    Controller ctrl;
    ctrl_init(&ctrl, &sim.p);

    Setpoint sp = { 0, 0, 0, 0 };
    int wp = 0;
    float wp_t = 0.0f, t = 0.0f;

    printf("t,x,y,z,roll,pitch,yaw,m0,m1,m2,m3\n");
    for (long step = 0; t < t_end; step++, t = (float)step * dt) {
        const Waypoint *w = &mission[wp];
        sp.x   = approach(sp.x,   w->x,   2.0f * dt);
        sp.y   = approach(sp.y,   w->y,   2.0f * dt);
        sp.z   = approach(sp.z,   w->z,   1.5f * dt);
        sp.yaw = approach(sp.yaw, w->yaw, 0.5f * dt);
        if (sp.x == w->x && sp.y == w->y && sp.z == w->z && sp.yaw == w->yaw) {
            wp_t += dt;
            if (wp_t >= w->hold_s && wp < N_WP - 1) { wp++; wp_t = 0.0f; }
        }

        Vec3 gyro, accel;
        sim_imu(&sim, &gyro, &accel);
        float motors[4];
        ctrl_update(&ctrl, &sp, sim.s.pos, sim.s.vel, gyro, accel, dt, motors);
        sim_step(&sim, motors, dt);

        if (step % 10 == 0)
            printf("%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f\n", t,
                   sim.s.pos.x, sim.s.pos.y, sim.s.pos.z,
                   sim.s.att.x, sim.s.att.y, sim.s.att.z,
                   motors[0], motors[1], motors[2], motors[3]);
    }
    fprintf(stderr, "end: pos=(%.2f, %.2f, %.2f) on_ground=%d waypoint=%d/%d\n",
            sim.s.pos.x, sim.s.pos.y, sim.s.pos.z, sim.s.on_ground, wp + 1, N_WP);
    return 0;
}

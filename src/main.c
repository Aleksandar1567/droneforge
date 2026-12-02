/*
 * droneforge demo: flies the demo mission (take-off -> square -> landing) without graphics.
 *   ./droneforge [seconds] > flight.csv     CSV on stdout, summary on stderr
 * The same simulator and controller run live in 3D in viewer/viewer.c (make fly).
 */
#include <stdio.h>
#include <stdlib.h>

#include "ctrl.h"
#include "mission.h"
#include "sim.h"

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

    Mission mission;
    mission_init(&mission, demo_mission, demo_mission_len);
    Setpoint sp = { 0, 0, 0, 0 };
    float t = 0.0f;

    printf("t,x,y,z,roll,pitch,yaw,m0,m1,m2,m3\n");
    for (long step = 0; t < t_end; step++, t = (float)step * dt) {
        mission_update(&mission, &sp, dt);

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
            sim.s.pos.x, sim.s.pos.y, sim.s.pos.z, sim.s.on_ground, mission.idx + 1, mission.n);
    return 0;
}

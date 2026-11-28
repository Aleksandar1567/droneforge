#include "minitest.h"
#include "ctrl.h"
#include "mixer.h"
#include "sim.h"

/* ---------- physics sanity ---------- */

TEST(free_fall) {
    Sim s; sim_init(&s, 1);
    s.p.drag = 0; s.s.pos.z = 10.0f; s.s.on_ground = 0;
    float zero[4] = { 0, 0, 0, 0 };
    for (int i = 0; i < 1000; i++) sim_step(&s, zero, 0.001f);
    CHECK_NEAR(s.s.vel.z, -GRAVITY, 0.05);
    CHECK_NEAR(s.s.pos.z, 10.0f - 0.5f * GRAVITY, 0.05);
}

TEST(hover_throttle_holds_altitude) {
    Sim s; sim_init(&s, 1);
    s.p.drag = 0; s.s.pos.z = 10.0f; s.s.on_ground = 0;
    float h = sim_hover_throttle(&s.p);
    float cmd[4] = { h, h, h, h };
    for (int i = 0; i < 4; i++) s.s.motor[i] = h;
    for (int i = 0; i < 2000; i++) sim_step(&s, cmd, 0.001f);
    CHECK_NEAR(s.s.pos.z, 10.0f, 0.01);
}

TEST(stays_on_ground_without_thrust) {
    Sim s; sim_init(&s, 1);
    float zero[4] = { 0, 0, 0, 0 };
    for (int i = 0; i < 1000; i++) sim_step(&s, zero, 0.001f);
    CHECK_NEAR(s.s.pos.z, 0.0f, 1e-6);
    CHECK(s.s.on_ground);
}

TEST(mixer_roll_command_rolls_right_and_moves_right) {
    Sim s; sim_init(&s, 1);
    s.p.drag = 0; s.s.pos.z = 50.0f; s.s.on_ground = 0;
    float h = sim_hover_throttle(&s.p);
    for (int i = 0; i < 4; i++) s.s.motor[i] = h;
    float cmd[4];
    mixer_quad_x(h, 0.02f, 0, 0, cmd);                 /* + roll briefly */
    for (int i = 0; i < 100; i++) sim_step(&s, cmd, 0.001f);
    mixer_quad_x(h, -0.02f, 0, 0, cmd);                /* then brake the rotation */
    for (int i = 0; i < 100; i++) sim_step(&s, cmd, 0.001f);
    mixer_quad_x(h, 0, 0, 0, cmd);
    for (int i = 0; i < 300; i++) sim_step(&s, cmd, 0.001f);
    CHECK(s.s.att.x > 0.0f);                           /* positive roll */
    CHECK(s.s.vel.y < 0.0f);                           /* ... accelerates towards -y (right) */
}

/* ---------- closed loop ---------- */

typedef struct { Sim sim; Controller ctrl; Setpoint sp; } Rig;

static void rig_init(Rig *r) {
    sim_init(&r->sim, 777u);
    r->sim.gyro_noise = 0.01f;
    r->sim.accel_noise = 0.005f;
    r->sim.gyro_bias = v3(0.01f, -0.01f, 0.005f);
    ctrl_init(&r->ctrl, &r->sim.p);
    r->sp = (Setpoint){ 0, 0, 0, 0 };
}

static void rig_run(Rig *r, float seconds) {
    const float dt = 0.001f;
    long n = (long)(seconds / dt);
    for (long i = 0; i < n; i++) {
        Vec3 gyro, accel;
        float m[4];
        sim_imu(&r->sim, &gyro, &accel);
        ctrl_update(&r->ctrl, &r->sp, r->sim.s.pos, r->sim.s.vel, gyro, accel, dt, m);
        sim_step(&r->sim, m, dt);
    }
}

TEST(takeoff_and_hover) {
    Rig r; rig_init(&r);
    r.sp.z = 5.0f;
    rig_run(&r, 12.0f);
    CHECK_NEAR(r.sim.s.pos.z, 5.0f, 0.1);
    CHECK_NEAR(r.sim.s.pos.x, 0.0f, 0.1);
    CHECK_NEAR(r.sim.s.pos.y, 0.0f, 0.1);
    CHECK(fabsf(r.sim.s.att.x) < 0.05f && fabsf(r.sim.s.att.y) < 0.05f);
}

TEST(flies_to_waypoint) {
    Rig r; rig_init(&r);
    r.sp = (Setpoint){ 3.0f, -2.0f, 5.0f, 0 };
    rig_run(&r, 25.0f);
    CHECK_NEAR(r.sim.s.pos.x, 3.0f, 0.2);
    CHECK_NEAR(r.sim.s.pos.y, -2.0f, 0.2);
    CHECK_NEAR(r.sim.s.pos.z, 5.0f, 0.2);
}

TEST(rejects_constant_wind) {
    Rig r; rig_init(&r);
    r.sim.ext_force = v3(1.0f, 0.5f, 0);                 /* ~10 % of weight */
    r.sp.z = 5.0f;
    rig_run(&r, 40.0f);
    CHECK_NEAR(r.sim.s.pos.x, 0.0f, 0.3);
    CHECK_NEAR(r.sim.s.pos.y, 0.0f, 0.3);
}

TEST(holds_commanded_yaw) {
    Rig r; rig_init(&r);
    r.sp.z = 5.0f;
    r.sp.yaw = 1.0f;
    rig_run(&r, 12.0f);
    CHECK_NEAR(r.sim.s.att.z, 1.0f, 0.1);
}

TEST(lands_when_commanded) {
    Rig r; rig_init(&r);
    r.sp.z = 4.0f;
    rig_run(&r, 10.0f);
    r.sp.z = 0.0f;
    rig_run(&r, 15.0f);
    CHECK(r.sim.s.pos.z < 0.1f);
}

int main(void) {
    printf("sim + controller\n");
    RUN_TEST(free_fall);
    RUN_TEST(hover_throttle_holds_altitude);
    RUN_TEST(stays_on_ground_without_thrust);
    RUN_TEST(mixer_roll_command_rolls_right_and_moves_right);
    RUN_TEST(takeoff_and_hover);
    RUN_TEST(flies_to_waypoint);
    RUN_TEST(rejects_constant_wind);
    RUN_TEST(holds_commanded_yaw);
    RUN_TEST(lands_when_commanded);
    TEST_MAIN_END();
}

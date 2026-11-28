#include "minitest.h"
#include "pid.h"

TEST(p_only) {
    Pid p; pid_init(&p, 2.0f, 0, 0, -100, 100);
    CHECK_NEAR(pid_update(&p, 5.0f, 3.0f, 0.01f), 4.0f, 1e-6);
}

TEST(output_is_clamped) {
    Pid p; pid_init(&p, 10.0f, 0, 0, -1, 1);
    CHECK_NEAR(pid_update(&p, 100.0f, 0.0f, 0.01f), 1.0f, 1e-6);
    CHECK_NEAR(pid_update(&p, -100.0f, 0.0f, 0.01f), -1.0f, 1e-6);
}

TEST(integral_accumulates) {
    Pid p; pid_init(&p, 0, 2.0f, 0, -100, 100);
    float out = 0;
    for (int i = 0; i < 5; i++) out = pid_update(&p, 1.0f, 0.0f, 0.1f);   /* ki*err*t = 2*1*0.5 */
    CHECK_NEAR(out, 1.0f, 1e-5);
}

TEST(anti_windup_recovers_fast) {
    Pid p; pid_init(&p, 1.0f, 5.0f, 0, -1, 1);
    for (int i = 0; i < 100000; i++) pid_update(&p, 100.0f, 0.0f, 0.001f);   /* long saturation */
    CHECK(p.integral <= 1.0f);
    float out = 0;
    for (int i = 0; i < 100; i++) out = pid_update(&p, -1.0f, 0.0f, 0.001f); /* 0.1 s later: flipped */
    CHECK(out < 0.5f);                                                        /* without clamp it would stay at +1 */
}

TEST(no_derivative_kick_on_setpoint_step) {
    Pid p; pid_init(&p, 1.0f, 0, 5.0f, -1000, 1000);
    pid_update(&p, 0.0f, 0.0f, 0.01f);
    CHECK_NEAR(pid_update(&p, 10.0f, 0.0f, 0.01f), 10.0f, 1e-5);   /* only P, no D spike */
}

TEST(derivative_damps_measurement_change) {
    Pid p; pid_init(&p, 0, 0, 1.0f, -1000, 1000);
    pid_update(&p, 0.0f, 0.0f, 0.1f);
    CHECK_NEAR(pid_update(&p, 0.0f, 1.0f, 0.1f), -10.0f, 1e-4);    /* -kd * dm/dt */
}

TEST(drives_integrator_plant_to_setpoint) {
    Pid p; pid_init(&p, 2.0f, 0.5f, 0.0f, -10, 10);
    float x = 0, dt = 0.01f;
    for (int i = 0; i < 3000; i++) x += pid_update(&p, 1.0f, x, dt) * dt;   /* plant: x' = u */
    CHECK_NEAR(x, 1.0f, 0.01);
}

TEST(zero_dt_is_safe) {
    Pid p; pid_init(&p, 1, 1, 1, -1, 1);
    float o = pid_update(&p, 1.0f, 0.0f, 0.0f);
    CHECK(o == o);   /* not NaN */
}

int main(void) {
    printf("pid\n");
    RUN_TEST(p_only);
    RUN_TEST(output_is_clamped);
    RUN_TEST(integral_accumulates);
    RUN_TEST(anti_windup_recovers_fast);
    RUN_TEST(no_derivative_kick_on_setpoint_step);
    RUN_TEST(derivative_damps_measurement_change);
    RUN_TEST(drives_integrator_plant_to_setpoint);
    RUN_TEST(zero_dt_is_safe);
    TEST_MAIN_END();
}

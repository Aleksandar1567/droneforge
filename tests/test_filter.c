#include "minitest.h"
#include "filter.h"

TEST(lpf_converges_to_step) {
    Lpf f; lpf_init(&f, 10.0f, 1000.0f);
    lpf_update(&f, 0.0f);
    float y = 0;
    for (int i = 0; i < 2000; i++) y = lpf_update(&f, 1.0f);
    CHECK_NEAR(y, 1.0f, 1e-3);
}

TEST(lpf_attenuates_high_frequency) {
    Lpf f; lpf_init(&f, 10.0f, 1000.0f);
    float peak = 0;
    for (int i = 0; i < 5000; i++) {
        float x = sinf(2.0f * PI_F * 200.0f * (float)i / 1000.0f);   /* 200 Hz */
        float y = lpf_update(&f, x);
        if (i > 1000 && fabsf(y) > peak) peak = fabsf(y);
    }
    CHECK(peak < 0.1f);
}

TEST(accel_to_angles_roundtrip) {
    float roll = 0.3f, pitch = -0.2f;
    Vec3 g = v3(-sinf(pitch), cosf(pitch) * sinf(roll), cosf(pitch) * cosf(roll));
    float r, p;
    accel_to_roll_pitch(g, &r, &p);
    CHECK_NEAR(r, roll, 1e-5);
    CHECK_NEAR(p, pitch, 1e-5);
}

TEST(level_is_zero) {
    float r, p;
    accel_to_roll_pitch(v3(0, 0, 1), &r, &p);
    CHECK_NEAR(r, 0, 1e-6);
    CHECK_NEAR(p, 0, 1e-6);
}

TEST(comp_filter_rejects_gyro_bias) {
    CompFilter c; comp_init(&c, 0.98f);
    Vec3 accel = v3(0, 0, 1);          /* level */
    Vec3 gyro  = v3(0.05f, 0.0f, 0);   /* pure bias: 0.05 rad/s */
    for (int i = 0; i < 5000; i++) comp_update(&c, gyro, accel, 0.001f);
    CHECK(fabsf(c.roll) < 0.005f);     /* ~bias * tau, tau = k dt/(1-k) = 49 ms */
}

TEST(comp_filter_follows_rotation) {
    CompFilter c; comp_init(&c, 0.98f);
    float true_roll = 0.0f;
    for (int i = 0; i < 2000; i++) {   /* 1 rad/s for 2 s -> 2 rad would flip; use 0.3 s */
        if (i < 300) true_roll += 1.0f * 0.001f;
        Vec3 g = v3(0, sinf(true_roll), cosf(true_roll));
        comp_update(&c, v3(i < 300 ? 1.0f : 0.0f, 0, 0), g, 0.001f);
    }
    CHECK_NEAR(c.roll, 0.3f, 0.01);
}

int main(void) {
    printf("filter\n");
    RUN_TEST(lpf_converges_to_step);
    RUN_TEST(lpf_attenuates_high_frequency);
    RUN_TEST(accel_to_angles_roundtrip);
    RUN_TEST(level_is_zero);
    RUN_TEST(comp_filter_rejects_gyro_bias);
    RUN_TEST(comp_filter_follows_rotation);
    TEST_MAIN_END();
}

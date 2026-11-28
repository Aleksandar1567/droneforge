#include "minitest.h"
#include "mixer.h"

TEST(throttle_only) {
    float m[4];
    mixer_quad_x(0.5f, 0, 0, 0, m);
    for (int i = 0; i < 4; i++) CHECK_NEAR(m[i], 0.5f, 1e-6);
}

TEST(roll_adds_thrust_on_left) {
    float m[4];
    mixer_quad_x(0.5f, 0.1f, 0, 0, m);
    CHECK(m[2] > m[0] && m[3] > m[1]);                 /* left (M2,M3) > right (M0,M1) */
    CHECK_NEAR(m[0], m[1], 1e-6);
}

TEST(pitch_adds_thrust_on_rear) {
    float m[4];
    mixer_quad_x(0.5f, 0, 0.1f, 0, m);
    CHECK(m[1] > m[0] && m[2] > m[3]);                 /* rear (M1,M2) > front (M0,M3) */
}

TEST(yaw_splits_diagonals) {
    float m[4];
    mixer_quad_x(0.5f, 0, 0, 0.1f, m);
    CHECK(m[1] > m[0] && m[3] > m[2]);
    CHECK_NEAR(m[0], m[2], 1e-6);
}

TEST(mean_preserved_when_not_saturated) {
    float m[4];
    mixer_quad_x(0.5f, 0.1f, -0.05f, 0.03f, m);
    CHECK_NEAR((m[0] + m[1] + m[2] + m[3]) / 4.0f, 0.5f, 1e-6);
}

TEST(saturation_shifts_but_keeps_differences) {
    float m[4];
    mixer_quad_x(0.95f, 0.3f, 0, 0, m);                /* would be 1.25 / 0.65 */
    for (int i = 0; i < 4; i++) CHECK(m[i] >= 0.0f && m[i] <= 1.0f);
    CHECK_NEAR(m[2] - m[0], 0.6f, 1e-5);              /* roll authority fully kept */
}

TEST(random_commands_always_in_range) {
    unsigned s = 1;
    for (int n = 0; n < 20000; n++) {
        float v[4];
        for (int i = 0; i < 4; i++) {
            s = s * 1664525u + 1013904223u;
            v[i] = ((float)(s >> 8) / 16777216.0f - 0.5f) * 4.0f;   /* [-2,2] */
        }
        float m[4];
        mixer_quad_x((v[0] + 2.0f) / 4.0f, v[1], v[2], v[3], m);
        for (int i = 0; i < 4; i++) CHECK(m[i] >= 0.0f && m[i] <= 1.0f);
    }
}

int main(void) {
    printf("mixer\n");
    RUN_TEST(throttle_only);
    RUN_TEST(roll_adds_thrust_on_left);
    RUN_TEST(pitch_adds_thrust_on_rear);
    RUN_TEST(yaw_splits_diagonals);
    RUN_TEST(mean_preserved_when_not_saturated);
    RUN_TEST(saturation_shifts_but_keeps_differences);
    RUN_TEST(random_commands_always_in_range);
    TEST_MAIN_END();
}

#include <math.h>

#include "unity.h"
#include "controls/motion_profile.h"

#define DT 0.001f

static motion_profile_t p;

void setUp(void) {
    p = (motion_profile_t){0};
}

void tearDown(void) {}

void test_trapezoidal_starts_from_measured_and_reaches_goal(void) {
    float pos = motion_profile_trapezoidal(&p, 1000.0f, 200.0f, 500.0f, 2000.0f, DT);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, pos);

    for (int i = 0; i < 5000 && !motion_profile_at_goal(&p, 1000.0f); i++) {
        TEST_ASSERT_TRUE(fabsf(p.vel) <= 500.0f);
        motion_profile_trapezoidal(&p, 1000.0f, 0.0f, 500.0f, 2000.0f, DT);
    }
    TEST_ASSERT_TRUE(motion_profile_at_goal(&p, 1000.0f));
}

void test_trapezoidal_never_overshoots(void) {
    for (int i = 0; i < 5000; i++) {
        float pos = motion_profile_trapezoidal(&p, -300.0f, 0.0f, 500.0f, 2000.0f, DT);
        TEST_ASSERT_TRUE(pos >= -300.0f);
    }
}

void test_velocity_ramps_at_accel_then_holds(void) {
    motion_profile_velocity(&p, 500.0f, 0.0f, 1000.0f, DT);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, p.vel);

    for (int i = 0; i < 1000; i++) {
        motion_profile_velocity(&p, 500.0f, 0.0f, 1000.0f, DT);
    }
    TEST_ASSERT_EQUAL_FLOAT(500.0f, p.vel);
}

void test_reset_restarts_from_measured(void) {
    motion_profile_velocity(&p, 500.0f, 0.0f, 1000.0f, DT);
    motion_profile_reset(&p);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.vel);

    float pos = motion_profile_velocity(&p, 0.0f, 123.0f, 1000.0f, DT);
    TEST_ASSERT_EQUAL_FLOAT(123.0f, pos);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_trapezoidal_starts_from_measured_and_reaches_goal);
    RUN_TEST(test_trapezoidal_never_overshoots);
    RUN_TEST(test_velocity_ramps_at_accel_then_holds);
    RUN_TEST(test_reset_restarts_from_measured);
    return UNITY_END();
}

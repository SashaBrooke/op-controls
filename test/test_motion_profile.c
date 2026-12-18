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

void test_track_still_goal_like_trapezoid_without_overshoot(void) {
    float max_pos = -1.0e9f;
    for (int i = 0; i < 5000; i++) {
        float pos = motion_profile_track(&p, 1000.0f, 0.0f, 0.0f, 500.0f, 2000.0f,
                                         -INFINITY, INFINITY, DT);
        max_pos = fmaxf(max_pos, pos);
        TEST_ASSERT_TRUE(fabsf(p.vel) <= 500.0f + 0.01f);
    }
    TEST_ASSERT_TRUE(motion_profile_at_goal(&p, 1000.0f));
    TEST_ASSERT_TRUE(max_pos <= 1000.0f + 0.01f);
}

void test_track_moving_goal_matches_its_velocity(void) {
    float goal = 500.0f;
    for (int i = 0; i < 3000; i++) {
        goal += 200.0f * DT;
        motion_profile_track(&p, goal, 200.0f, 0.0f, 1000.0f, 2000.0f, -INFINITY, INFINITY, DT);
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 200.0f, p.vel);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, goal, p.pos);
}

void test_track_never_passes_a_bound_and_stops_on_it(void) {
    // Goal moving through the upper bound at full speed
    float goal = 0.0f;
    for (int i = 0; i < 5000; i++) {
        goal += 800.0f * DT;
        float pos = motion_profile_track(&p, goal, 800.0f, 0.0f, 1000.0f, 2000.0f,
                                         -INFINITY, 1500.0f, DT);
        TEST_ASSERT_TRUE(pos <= 1500.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1500.0f, p.pos);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.vel);
}

void test_track_brakes_in_time_for_a_bound(void) {
    // Already fast, with the lower bound close: slows at a_max, no harder
    p = (motion_profile_t){ .pos = 1000.0f, .vel = -1000.0f, .active = true };
    float prev_vel = p.vel;
    for (int i = 0; i < 2000; i++) {
        float pos = motion_profile_track(&p, -5000.0f, 0.0f, 0.0f, 1000.0f, 2000.0f,
                                         0.0f, INFINITY, DT);
        TEST_ASSERT_TRUE(pos >= 0.0f);
        // Slows at a_max at most, apart from landing on the bound (a few counts/s left)
        TEST_ASSERT_TRUE(fabsf(p.vel - prev_vel) <= 2000.0f * DT + 0.01f ||
                         (p.vel == 0.0f && fabsf(prev_vel) <= 5.0f));
        prev_vel = p.vel;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, p.pos);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_trapezoidal_starts_from_measured_and_reaches_goal);
    RUN_TEST(test_trapezoidal_never_overshoots);
    RUN_TEST(test_velocity_ramps_at_accel_then_holds);
    RUN_TEST(test_reset_restarts_from_measured);
    RUN_TEST(test_track_still_goal_like_trapezoid_without_overshoot);
    RUN_TEST(test_track_moving_goal_matches_its_velocity);
    RUN_TEST(test_track_never_passes_a_bound_and_stops_on_it);
    RUN_TEST(test_track_brakes_in_time_for_a_bound);
    return UNITY_END();
}

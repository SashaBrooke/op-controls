#include <math.h>

#include "unity.h"
#include "controls/motion_module.h"
#include "utils/rotary_utils.h"

#define FULL_TURN 4096.0f
#define DT 0.001f

static axis_control_input_t cmd;

void setUp(void) {
    motion_module_init(opcomms_intcomm_Axis_PAN, FULL_TURN);
    cmd = (axis_control_input_t){
        .mode = opcomms_intcomm_GimbalMode_ARMED,
        .motion_params = { .max_vel = 1000.0f, .max_accel = 4000.0f },
    };
}

void tearDown(void) {}

static motion_plan_t step(float measured) {
    return motion_module_step(opcomms_intcomm_Axis_PAN, &cmd, false, measured, DT);
}

/* Follows its own targets exactly, so the plan is the whole path */
static float follow_to_setpoint(float start, int max_steps, bool (*check)(float)) {
    float pos = start;
    for (int i = 0; i < max_steps; i++) {
        motion_plan_t plan = step(pos);
        TEST_ASSERT_TRUE(plan.drive_enabled);
        TEST_ASSERT_TRUE(plan.target_raw >= 0.0f && plan.target_raw < FULL_TURN);
        if (check != NULL) {
            TEST_ASSERT_TRUE(check(plan.target_raw));
        }
        pos = plan.target_raw;
    }
    return pos;
}

static bool inside_wrapped_limits(float raw) {
    // Limits 3800 -> 400 through zero
    return raw >= 3800.0f - 0.01f || raw <= 400.0f + 0.01f;
}

void test_bounded_limits_through_zero_take_the_allowed_way(void) {
    cmd.lower_limit_raw = 3800.0f;
    cmd.upper_limit_raw = 400.0f;
    cmd.setpoint_raw = 3900.0f;

    // 300 -> 3900 is shorter through 2000, but that is outside the limits
    float end = follow_to_setpoint(300.0f, 3000, inside_wrapped_limits);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3900.0f, end);
}

static bool short_way_across_zero(float raw) {
    return raw >= 3900.0f - 0.01f || raw <= 100.0f + 0.01f;
}

void test_continuous_takes_the_shortest_way_across_zero(void) {
    cmd.lower_limit_raw = GIMBAL_360_ROM;
    cmd.upper_limit_raw = GIMBAL_360_ROM;
    cmd.setpoint_raw = 100.0f;

    float end = follow_to_setpoint(3900.0f, 2000, short_way_across_zero);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, end);
}

void test_bounded_limits_without_wrap(void) {
    cmd.lower_limit_raw = 1000.0f;
    cmd.upper_limit_raw = 3000.0f;
    cmd.setpoint_raw = 2500.0f;

    float end = follow_to_setpoint(1200.0f, 3000, NULL);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2500.0f, end);
}

void test_drive_off_unless_armed_or_with_a_fault(void) {
    cmd.mode = opcomms_intcomm_GimbalMode_HOMING;
    motion_plan_t plan = step(1234.0f);
    TEST_ASSERT_FALSE(plan.drive_enabled);
    TEST_ASSERT_EQUAL_FLOAT(1234.0f, plan.target_raw);

    cmd.mode = opcomms_intcomm_GimbalMode_ARMED;
    plan = motion_module_step(opcomms_intcomm_Axis_PAN, &cmd, true, 1234.0f, DT);
    TEST_ASSERT_FALSE(plan.drive_enabled);
}

void test_axis_without_full_turn_is_never_driven(void) {
    motion_module_init(opcomms_intcomm_Axis_PAN, 0.0f);
    cmd.setpoint_raw = 100.0f;
    TEST_ASSERT_FALSE(step(50.0f).drive_enabled);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_bounded_limits_through_zero_take_the_allowed_way);
    RUN_TEST(test_continuous_takes_the_shortest_way_across_zero);
    RUN_TEST(test_bounded_limits_without_wrap);
    RUN_TEST(test_drive_off_unless_armed_or_with_a_fault);
    RUN_TEST(test_axis_without_full_turn_is_never_driven);
    return UNITY_END();
}

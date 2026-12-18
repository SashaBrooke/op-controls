#include <math.h>
#include "unity.h"
#include "controls/pid.h"
#include "gimbal/gimbal_state.h"

void setUp(void) {}
void tearDown(void) {}

void test_pid_proportional_and_output_clamping(void) {
    pid_params_t params = {
        .Kp = 2.0f, .Ki = 0.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -100.0f, .outLimMax = 100.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    float out = pid_update(&pid, 120.0f, 100.0f, 0.0f, 4095.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, pid.proportional);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, out);

    // Output should saturate at outLimMax
    out = pid_update(&pid, 300.0f, 100.0f, 0.0f, 4095.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, out);
}

void test_pid_integrator_clamping_and_reset(void) {
    pid_params_t params = {
        .Kp = 0.0f, .Ki = 10.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -100.0f, .outLimMax = 100.0f,
        .intLimMin = -25.0f, .intLimMax = 25.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    for (int i = 0; i < 20; i++) {
        pid_update(&pid, 100.0f, 0.0f, 0.0f, 4095.0f, 0.01f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, pid.integrator);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, pid.output);

    pid_reset(&pid);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, pid.proportional);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, pid.integrator);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, pid.differentiator);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, pid.output);
}

void test_pid_apply_params_preserves_and_clamps_state(void) {
    pid_params_t initial = {
        .Kp = 1.0f, .Ki = 10.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -100.0f, .outLimMax = 100.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(initial, 4096.0f);

    // Trapezoidal rule: step 1 adds 5.0, steps 2..5 add 10.0 each -> 45.0 (< 50.0 ceiling)
    for (int i = 0; i < 5; i++) {
        pid_update(&pid, 10.0f, 0.0f, 0.0f, 4095.0f, 0.1f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f, pid.integrator);

    // Tighten integrator limit to 20.0 without resetting state
    pid_params_t updated = initial;
    updated.Kp = 3.5f;
    updated.intLimMax = 20.0f;
    pid_apply_params(&pid, &updated);

    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.5f, pid.params.Kp);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, pid.integrator);
}

void test_pid_derivative_low_pass_filter(void) {
    pid_params_t params = {
        .Kp = 0.0f, .Ki = 0.0f, .Kd = 1.0f, .tau = 0.02f,
        .outLimMin = -1000.0f, .outLimMax = 1000.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    // First update has no previous measurement, so no derivative
    float out = pid_update(&pid, 0.0f, 0.0f, GIMBAL_360_ROM, GIMBAL_360_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, pid.differentiator);

    // Step measurement from 0 -> 20: D = -(2*1.0*(20-0) + 0) / (0.04 + 0.01) = -800.0
    out = pid_update(&pid, 0.0f, 20.0f, GIMBAL_360_ROM, GIMBAL_360_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -800.0f, pid.differentiator);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -800.0f, out);

    // Second step with constant measurement (20 -> 20): decays by (2*tau - T)/(2*tau + T) = 0.03/0.05 = 0.6
    out = pid_update(&pid, 0.0f, 20.0f, GIMBAL_360_ROM, GIMBAL_360_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -480.0f, pid.differentiator);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -480.0f, out);
}

void test_pid_derivative_no_kick_after_reset_or_across_zero(void) {
    pid_params_t params = {
        .Kp = 0.0f, .Ki = 0.0f, .Kd = 1.0f, .tau = 0.02f,
        .outLimMin = -1000.0f, .outLimMax = 1000.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    // First update after setup, far from zero: no kick
    pid_update(&pid, 2000.0f, 2000.0f, GIMBAL_DEFAULT_UNSET_ROM, GIMBAL_DEFAULT_UNSET_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, pid.differentiator);

    // Crossing the encoder's zero (4095 -> 1) is a change of 2, not -4094
    pid_update(&pid, 4095.0f, 4095.0f, GIMBAL_DEFAULT_UNSET_ROM, GIMBAL_DEFAULT_UNSET_ROM, 0.01f);
    pid_reset(&pid);
    pid_update(&pid, 4095.0f, 4095.0f, GIMBAL_DEFAULT_UNSET_ROM, GIMBAL_DEFAULT_UNSET_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, pid.differentiator);
    pid_update(&pid, 1.0f, 1.0f, GIMBAL_DEFAULT_UNSET_ROM, GIMBAL_DEFAULT_UNSET_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -80.0f, pid.differentiator);
}

void test_pid_rotary_shortest_path_wraparound(void) {
    pid_params_t params = {
        .Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -500.0f, .outLimMax = 500.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    // Crossing 0/4096 forward: 4000 -> 100 is +196 ticks (not -3900)
    float out = pid_update(&pid, 100.0f, 4000.0f, GIMBAL_360_ROM, GIMBAL_360_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 196.0f, out);

    // Crossing 0/4096 backward: 100 -> 4000 is -196 ticks (not +3900)
    out = pid_update(&pid, 4000.0f, 100.0f, GIMBAL_360_ROM, GIMBAL_360_ROM, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -196.0f, out);
}

void test_pid_constrained_limits_avoid_forbidden_region(void) {
    pid_params_t params = {
        .Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -5000.0f, .outLimMax = 5000.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    // Allowed region [500, 3500]: moving 3400 -> 600 must go backward (-2800), not forward across forbidden gap (+1296)
    float out = pid_update(&pid, 600.0f, 3400.0f, 500.0f, 3500.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -2800.0f, out);
}

void test_pid_out_of_limits_recovery_drives_to_nearest_limit(void) {
    pid_params_t params = {
        .Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -100.0f, .outLimMax = 100.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    // Allowed region [1000, 2000]: measurement at 2100 is closest to 2000 -> drive negative (-100)
    float out = pid_update(&pid, 1500.0f, 2100.0f, 1000.0f, 2000.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -100.0f, out);

    // Measurement at 900 is closest to 1000 -> drive positive (+100)
    out = pid_update(&pid, 1500.0f, 900.0f, 1000.0f, 2000.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, out);
}

void test_pid_normalise_output(void) {
    pid_params_t params = {
        .Kp = 1.0f, .Ki = 0.0f, .Kd = 0.0f, .tau = 0.0f,
        .outLimMin = -100.0f, .outLimMax = 100.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);
    pid.output = 50.0f;

    float norm = pid_normalise_output(&pid, 0.0f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 750.0f, norm);
}

void test_pid_feedforward_adds_kv_times_velocity_and_clamps(void) {
    pid_params_t params = {
        .Kp = 0.0f, .outLimMin = -100.0f, .outLimMax = 100.0f, .Kv = 0.05f,
    };
    pid_controller_t pid = pid_setup(params, 4096.0f);

    TEST_ASSERT_FLOAT_WITHIN(0.001f, 15.0f, pid_add_feedforward(&pid, 5.0f, 200.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -100.0f, pid_add_feedforward(&pid, -50.0f, -2000.0f));

    // Kv 0 (the default) changes nothing
    pid.params.Kv = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, pid_add_feedforward(&pid, 5.0f, 200.0f));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_pid_proportional_and_output_clamping);
    RUN_TEST(test_pid_integrator_clamping_and_reset);
    RUN_TEST(test_pid_derivative_no_kick_after_reset_or_across_zero);
    RUN_TEST(test_pid_feedforward_adds_kv_times_velocity_and_clamps);
    RUN_TEST(test_pid_apply_params_preserves_and_clamps_state);
    RUN_TEST(test_pid_derivative_low_pass_filter);
    RUN_TEST(test_pid_rotary_shortest_path_wraparound);
    RUN_TEST(test_pid_constrained_limits_avoid_forbidden_region);
    RUN_TEST(test_pid_out_of_limits_recovery_drives_to_nearest_limit);
    RUN_TEST(test_pid_normalise_output);
    return UNITY_END();
}

#include "unity.h"
#include "gimbal/gimbal_homing.h"
#include "hardware_configuration.h"

#define PAN  opcomms_intcomm_Axis_PAN
#define TILT opcomms_intcomm_Axis_TILT

static gimbal_state_t state;
static gimbal_homing_run_t run;

void setUp(void) {
    setup_gimbal_state(&state);
    run = (gimbal_homing_run_t){0};
}

void tearDown(void) {}

static homing_event_t event(opcomms_intcomm_Axis axis, opcomms_intcomm_HomingPhase phase) {
    float o = (axis == TILT) ? 100.0f : 0.0f;  // Tell the axes apart
    return (homing_event_t){
        .axis  = axis,
        .seq   = state.homing_seq,
        .phase = phase,
        .result = {
            .hw_lower_raw = 1000.0f + o,
            .hw_upper_raw = 3000.0f + o,
            .sw_lower_raw = 1050.0f + o,
            .sw_upper_raw = 2950.0f + o,
            .final_raw    = 2000.0f + o,
        },
    };
}

static gimbal_homing_apply_t apply(opcomms_intcomm_Axis axis, opcomms_intcomm_HomingPhase phase) {
    homing_event_t evt = event(axis, phase);
    return gimbal_homing_apply_event(&state, &run, &evt);
}

static void assert_limits_unset(opcomms_intcomm_Axis axis) {
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, state.axes[axis].lower_limit);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, state.axes[axis].upper_limit);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, state.axes[axis].lower_hw_limit);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, state.axes[axis].upper_hw_limit);
}

void test_start_only_from_free(void) {
    state.gimbal_mode = opcomms_intcomm_GimbalMode_ARMED;
    TEST_ASSERT_EQUAL(GIMBAL_HOMING_NOT_FREE, gimbal_homing_start(&state));
    TEST_ASSERT_EQUAL_UINT32(0, state.homing_seq);

    state.gimbal_mode = opcomms_intcomm_GimbalMode_HOMING;
    TEST_ASSERT_EQUAL(GIMBAL_HOMING_ALREADY_ACTIVE, gimbal_homing_start(&state));
    TEST_ASSERT_EQUAL_UINT32(0, state.homing_seq);
}

void test_start_clears_every_axis_and_bumps_seq(void) {
    for (int i = 0; i < 2; i++) {
        state.axes[i].lower_limit = 1.0f;
        state.axes[i].upper_limit = 2.0f;
        state.axes[i].lower_hw_limit = 0.5f;
        state.axes[i].upper_hw_limit = 2.5f;
        state.axes[i].homing_phase = opcomms_intcomm_HomingPhase_DONE;
    }

    TEST_ASSERT_EQUAL(GIMBAL_HOMING_STARTED, gimbal_homing_start(&state));
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, state.gimbal_mode);
    TEST_ASSERT_EQUAL_UINT32(1, state.homing_seq);
    assert_limits_unset(PAN);
    assert_limits_unset(TILT);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, state.axes[PAN].homing_phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, state.axes[TILT].homing_phase);
}

#if TILT_AXIS_PRESENT
void test_phase_events_update_only_that_axis_phase(void) {
    gimbal_homing_start(&state);
    gimbal_homing_apply_t applied = apply(TILT, opcomms_intcomm_HomingPhase_SEEK_UPPER);

    TEST_ASSERT_TRUE(applied.status_changed);
    TEST_ASSERT_FALSE(applied.publish);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_UPPER, state.axes[TILT].homing_phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, state.axes[PAN].homing_phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, state.gimbal_mode);
}

void test_no_limits_until_every_axis_is_done(void) {
    gimbal_homing_start(&state);
    gimbal_homing_apply_t applied = apply(PAN, opcomms_intcomm_HomingPhase_DONE);

    // Pan is done, but nothing is set until tilt is too
    TEST_ASSERT_FALSE(applied.publish);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, state.gimbal_mode);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, state.axes[PAN].homing_phase);
    assert_limits_unset(PAN);
    assert_limits_unset(TILT);

    applied = apply(TILT, opcomms_intcomm_HomingPhase_DONE);
    TEST_ASSERT_TRUE(applied.publish);
    TEST_ASSERT_TRUE(applied.status_changed);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, state.gimbal_mode);

    TEST_ASSERT_EQUAL_FLOAT(1000.0f, state.axes[PAN].lower_hw_limit);
    TEST_ASSERT_EQUAL_FLOAT(3000.0f, state.axes[PAN].upper_hw_limit);
    TEST_ASSERT_EQUAL_FLOAT(1050.0f, state.axes[PAN].lower_limit);
    TEST_ASSERT_EQUAL_FLOAT(2950.0f, state.axes[PAN].upper_limit);
    TEST_ASSERT_EQUAL_FLOAT(2000.0f, state.axes[PAN].position_setpoint);
    TEST_ASSERT_EQUAL_FLOAT(1100.0f, state.axes[TILT].lower_hw_limit);
    TEST_ASSERT_EQUAL_FLOAT(3100.0f, state.axes[TILT].upper_hw_limit);
    TEST_ASSERT_EQUAL_FLOAT(1150.0f, state.axes[TILT].lower_limit);
    TEST_ASSERT_EQUAL_FLOAT(3050.0f, state.axes[TILT].upper_limit);
    TEST_ASSERT_EQUAL_FLOAT(2100.0f, state.axes[TILT].position_setpoint);
    TEST_ASSERT_TRUE(gimbal_state_limits_set(&state));
}

#else
void test_axis_not_present_is_not_waited_for(void) {
    gimbal_homing_start(&state);

    // Ignored even if reported
    TEST_ASSERT_FALSE(apply(TILT, opcomms_intcomm_HomingPhase_FAILED).publish);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, state.gimbal_mode);

    TEST_ASSERT_TRUE(apply(PAN, opcomms_intcomm_HomingPhase_DONE).publish);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, state.gimbal_mode);
    TEST_ASSERT_EQUAL_FLOAT(1050.0f, state.axes[PAN].lower_limit);
    assert_limits_unset(TILT);
    TEST_ASSERT_TRUE(gimbal_state_limits_set(&state));
}

#endif

void test_continuous_done_sets_360_limits(void) {
    gimbal_homing_start(&state);
#if TILT_AXIS_PRESENT
    apply(TILT, opcomms_intcomm_HomingPhase_DONE);
#endif
    homing_event_t evt = event(PAN, opcomms_intcomm_HomingPhase_DONE);
    evt.result = (homing_result_t){
        .continuous = true,
        .hw_lower_raw = GIMBAL_360_ROM, .hw_upper_raw = GIMBAL_360_ROM,
        .sw_lower_raw = GIMBAL_360_ROM, .sw_upper_raw = GIMBAL_360_ROM,
        .final_raw = 42.0f,
    };
    gimbal_homing_apply_event(&state, &run, &evt);

    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_360_ROM, state.axes[PAN].lower_limit);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_360_ROM, state.axes[PAN].upper_hw_limit);
    TEST_ASSERT_EQUAL_FLOAT(42.0f, state.axes[PAN].position_setpoint);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, state.gimbal_mode);
}

#if TILT_AXIS_PRESENT
void test_one_axis_failing_frees_and_sets_no_limits(void) {
    gimbal_homing_start(&state);
    apply(PAN, opcomms_intcomm_HomingPhase_DONE);
    gimbal_homing_apply_t applied = apply(TILT, opcomms_intcomm_HomingPhase_FAILED);

    TEST_ASSERT_TRUE(applied.publish);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, state.gimbal_mode);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, state.axes[TILT].homing_phase);
    assert_limits_unset(PAN);
    assert_limits_unset(TILT);
}

void test_failure_before_other_axis_is_done_sets_no_limits_later(void) {
    gimbal_homing_start(&state);
    apply(TILT, opcomms_intcomm_HomingPhase_FAILED);

    // Pan finishing just after (already in flight) changes nothing
    TEST_ASSERT_FALSE(apply(PAN, opcomms_intcomm_HomingPhase_DONE).publish);
    assert_limits_unset(PAN);
}

void test_events_from_an_earlier_run_are_ignored(void) {
    gimbal_homing_start(&state);
    apply(PAN, opcomms_intcomm_HomingPhase_DONE);
    homing_event_t stale = event(TILT, opcomms_intcomm_HomingPhase_DONE);
    state.gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
    gimbal_homing_start(&state);

    gimbal_homing_apply_t applied = gimbal_homing_apply_event(&state, &run, &stale);
    TEST_ASSERT_FALSE(applied.publish);
    TEST_ASSERT_FALSE(applied.status_changed);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, state.gimbal_mode);

    // Pan's DONE from the earlier run does not count towards this one
    TEST_ASSERT_FALSE(apply(TILT, opcomms_intcomm_HomingPhase_DONE).publish);
    assert_limits_unset(PAN);
}
#endif

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_start_only_from_free);
    RUN_TEST(test_start_clears_every_axis_and_bumps_seq);
#if TILT_AXIS_PRESENT
    RUN_TEST(test_phase_events_update_only_that_axis_phase);
    RUN_TEST(test_no_limits_until_every_axis_is_done);
    RUN_TEST(test_one_axis_failing_frees_and_sets_no_limits);
    RUN_TEST(test_failure_before_other_axis_is_done_sets_no_limits_later);
    RUN_TEST(test_events_from_an_earlier_run_are_ignored);
#else
    RUN_TEST(test_axis_not_present_is_not_waited_for);
#endif
    RUN_TEST(test_continuous_done_sets_360_limits);
    return UNITY_END();
}

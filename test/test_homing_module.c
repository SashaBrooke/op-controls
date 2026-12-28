#include <math.h>

#include "unity.h"
#include "controls/homing_module.h"
#include "utils/rotary_utils.h"

#define FULL_TURN 4096.0f
#define DT_US     1000U
#define DT_S      0.001f

static const homing_params_t PARAMS = {
    .full_turn           = FULL_TURN,
    .seek_vel            = 500.0f,
    .accel               = 1500.0f,
    .max_lead            = 100.0f,
    .max_clear_dist      = 400.0f,
    .soft_limit_offset   = 50.0f,
    .min_rom             = 200.0f,
    .full_turn_margin    = 100.0f,
    .settle_tol          = 5.0f,
    .settle_time_us      = 50000,
    .stop_hold_us        = 20000,
    .release_debounce_us = 5000,
    .timeout_us          = 30000000,
};

/*
 * Simulated axis: follows the target at up to PLANT_SPEED, stays put with the
 * drive off. Positions are unwrapped; the module only sees them wrapped.
 */
#define PLANT_SPEED 2000.0f  // raw units / sec

static float    sim_pos;
static bool     has_switches;
static float    lower_sw;   // Pressed at or below
static float    upper_sw;   // Pressed at or above
static bool     stuck;      // Axis does not move
static bool     lower_stuck_pressed;
static uint64_t now_us;
static uint32_t seq;
static opcomms_intcomm_GimbalMode mode;
static bool     fault_active;

static bool     auto_finish;  // Finish as soon as ready, as the control task does with one axis
static homing_output_t last;
static opcomms_intcomm_HomingPhase phase_log[16];
static int      phase_count;
static int      max_lead_seen_x10;

static bool at_lower(void) {
    return lower_stuck_pressed || (has_switches && sim_pos <= lower_sw);
}

static bool at_upper(void) {
    return has_switches && sim_pos >= upper_sw;
}

static homing_output_t step(void) {
    homing_input_t in = {
        .mode         = mode,
        .seq          = seq,
        .fault_active = fault_active,
        .at_lower     = at_lower(),
        .at_upper     = at_upper(),
        .measured_raw = wrap_rotary(sim_pos, FULL_TURN),
        .dt_sec       = DT_S,
        .now_us       = now_us,
    };
    last = homing_module_step(opcomms_intcomm_Axis_PAN, &in);

    if (last.event_pending) {
        if (phase_count < 16) {
            phase_log[phase_count++] = last.event.phase;
        }
        homing_module_event_sent(opcomms_intcomm_Axis_PAN, &last.event);
    }
    if (last.warning_changed) {
        homing_module_warning_sent(opcomms_intcomm_Axis_PAN, &last.warning);
    }

    if (last.drive_enabled) {
        float err = 0.0f;
        calculate_rotary_error(&err, in.measured_raw, last.target_raw, FULL_TURN);
        int lead_x10 = (int)(fabsf(err) * 10.0f);
        if (lead_x10 > max_lead_seen_x10) {
            max_lead_seen_x10 = lead_x10;
        }
        if (!stuck) {
            float max_step = PLANT_SPEED * DT_S;
            sim_pos += fmaxf(-max_step, fminf(max_step, err));
        }
    }

    if (auto_finish && last.ready) {
        homing_module_finish(opcomms_intcomm_Axis_PAN);
    }

    now_us += DT_US;
    return last;
}

static void run_until_finished(uint32_t max_steps) {
    for (uint32_t i = 0; i < max_steps; i++) {
        step();
        if (last.phase == opcomms_intcomm_HomingPhase_DONE ||
            last.phase == opcomms_intcomm_HomingPhase_FAILED ||
            last.phase == opcomms_intcomm_HomingPhase_IDLE) {
            return;
        }
    }
}

static void start_homing(void) {
    mode = opcomms_intcomm_GimbalMode_HOMING;
    seq++;
}

void setUp(void) {
    homing_module_init(opcomms_intcomm_Axis_PAN, &PARAMS);
    sim_pos = 2000.0f;
    has_switches = true;
    lower_sw = 1000.0f;
    upper_sw = 3000.0f;
    stuck = false;
    lower_stuck_pressed = false;
    now_us = 1000000;
    seq = 0;
    mode = opcomms_intcomm_GimbalMode_FREE;
    fault_active = false;
    auto_finish = true;
    phase_count = 0;
    max_lead_seen_x10 = 0;
    last = (homing_output_t){0};
}

void tearDown(void) {}

void test_nothing_happens_until_homing_is_commanded(void) {
    homing_output_t out = step();
    TEST_ASSERT_FALSE(out.drive_enabled);
    TEST_ASSERT_FALSE(out.event_pending);
    TEST_ASSERT_FALSE(out.warning_changed);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, out.phase);
}

void test_full_run_goes_through_every_phase_in_order(void) {
    start_homing();
    run_until_finished(30000);

    const opcomms_intcomm_HomingPhase expected[] = {
        opcomms_intcomm_HomingPhase_SEEK_LOWER,
        opcomms_intcomm_HomingPhase_CLEAR_LOWER,
        opcomms_intcomm_HomingPhase_SEEK_UPPER,
        opcomms_intcomm_HomingPhase_CLEAR_UPPER,
        opcomms_intcomm_HomingPhase_SEEK_MIDDLE,
        opcomms_intcomm_HomingPhase_DONE,
    };
    TEST_ASSERT_EQUAL_INT(6, phase_count);
    TEST_ASSERT_EQUAL_INT_ARRAY(expected, phase_log, 6);
}

void test_done_reports_limits_and_settles_in_the_middle(void) {
    start_homing();
    run_until_finished(30000);

    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);
    TEST_ASSERT_TRUE(last.event_pending);
    const homing_result_t *r = &last.event.result;
    TEST_ASSERT_FALSE(r->continuous);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 1000.0f, r->hw_lower_raw);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 3000.0f, r->hw_upper_raw);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, r->hw_lower_raw + 50.0f, r->sw_lower_raw);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, r->hw_upper_raw - 50.0f, r->sw_upper_raw);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 2000.0f, r->final_raw);
    TEST_ASSERT_FLOAT_WITHIN(PARAMS.settle_tol, r->final_raw, sim_pos);
    TEST_ASSERT_EQUAL_UINT32(seq, last.event.seq);
}

void test_done_keeps_holding_the_middle_until_free(void) {
    start_homing();
    run_until_finished(30000);
    float final_raw = last.event.result.final_raw;

    for (int i = 0; i < 100; i++) {
        TEST_ASSERT_TRUE(step().drive_enabled);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, final_raw, last.target_raw);
    }
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);

    // FREE: drive off, and it stays where it is
    float pos = sim_pos;
    mode = opcomms_intcomm_GimbalMode_FREE;
    TEST_ASSERT_FALSE(step().drive_enabled);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);
    TEST_ASSERT_EQUAL_FLOAT(pos, sim_pos);
}

void test_ready_axis_holds_until_finished(void) {
    auto_finish = false;
    start_homing();
    for (int i = 0; i < 30000 && !last.ready; i++) {
        step();
    }
    TEST_ASSERT_TRUE(last.ready);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_MIDDLE, last.phase);

    // Waits, holding the middle with the drive on, and does not time out
    for (uint64_t t = 0; t < PARAMS.timeout_us; t += DT_US) {
        step();
    }
    TEST_ASSERT_TRUE(last.ready);
    TEST_ASSERT_TRUE(last.drive_enabled);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_MIDDLE, last.phase);
    TEST_ASSERT_FALSE(last.warning_changed);

    TEST_ASSERT_TRUE(homing_module_finish(opcomms_intcomm_Axis_PAN));
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, step().phase);
    TEST_ASSERT_TRUE(last.drive_enabled);
}

void test_finish_does_nothing_unless_ready(void) {
    start_homing();
    step();
    TEST_ASSERT_FALSE(homing_module_finish(opcomms_intcomm_Axis_PAN));
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, step().phase);
}

void test_knocked_off_the_middle_is_no_longer_ready(void) {
    auto_finish = false;
    start_homing();
    for (int i = 0; i < 30000 && !last.ready; i++) {
        step();
    }
    TEST_ASSERT_TRUE(last.ready);

    sim_pos += 50.0f;  // Pushed well outside settle_tol
    TEST_ASSERT_FALSE(step().ready);

    // Settles again, and must stay settled for the full time before ready
    int steps = 0;
    while (!step().ready) {
        steps++;
    }
    TEST_ASSERT_TRUE((uint64_t)steps * DT_US >= PARAMS.settle_time_us);
}

void test_limits_across_the_encoder_zero(void) {
    sim_pos = 300.0f;
    lower_sw = -500.0f;   // Raw 3596
    upper_sw = 900.0f;
    start_homing();
    run_until_finished(30000);

    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);
    const homing_result_t *r = &last.event.result;
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 3596.0f, r->hw_lower_raw);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 900.0f, r->hw_upper_raw);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 3646.0f, r->sw_lower_raw);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 850.0f, r->sw_upper_raw);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 200.0f, r->final_raw);
}

void test_switch_trip_holds_the_trip_angle_then_moves_off(void) {
    start_homing();
    while (!at_lower()) {
        TEST_ASSERT_TRUE(step().drive_enabled);
    }

    // The cycle the switch is seen: no ramp down, the target is the trip angle
    float trip_raw = wrap_rotary(sim_pos, FULL_TURN);
    step();
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_CLEAR_LOWER, last.phase);
    TEST_ASSERT_TRUE(last.drive_enabled);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, trip_raw, last.target_raw);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, last.velocity_raw);  // No feedforward while holding

    // It coasts further past the switch: held, so it's pulled back to the trip angle
    sim_pos -= 20.0f;
    for (uint64_t t = 2 * DT_US; t < PARAMS.stop_hold_us; t += DT_US) {
        TEST_ASSERT_TRUE(step().drive_enabled);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, trip_raw, last.target_raw);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5f, trip_raw, wrap_rotary(sim_pos, FULL_TURN));

    // Then it moves off the switch (upwards)
    for (int i = 0; i < 50; i++) {
        step();
    }
    TEST_ASSERT_TRUE(wrap_rotary(sim_pos, FULL_TURN) > trip_raw);
}

void test_a_failed_run_turns_the_drive_off(void) {
    lower_sw = 1950.0f;
    upper_sw = 2100.0f;  // Too close: fails at the upper switch
    start_homing();
    run_until_finished(30000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);
    TEST_ASSERT_FALSE(step().drive_enabled);
}

void test_seek_accelerates_from_rest(void) {
    start_homing();
    step();
    float err = 0.0f;
    calculate_rotary_error(&err, 2000.0f, last.target_raw, FULL_TURN);

    // One step at full speed would be 0.5; starting from rest it is far less
    TEST_ASSERT_TRUE(err < 0.0f);
    TEST_ASSERT_TRUE(fabsf(err) < 0.01f);
}

void test_seek_target_never_leads_too_far(void) {
    stuck = true;
    start_homing();
    for (int i = 0; i < 2000; i++) {
        step();
    }
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, last.phase);
    TEST_ASSERT_TRUE(max_lead_seen_x10 <= (int)(PARAMS.max_lead * 10.0f) + 1);
}

void test_full_turn_without_a_switch_is_continuous(void) {
    has_switches = false;
    start_homing();
    run_until_finished(40000);

    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);
    TEST_ASSERT_TRUE(last.event_pending);
    const homing_result_t *r = &last.event.result;
    TEST_ASSERT_TRUE(r->continuous);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_360_ROM, r->sw_lower_raw);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_360_ROM, r->sw_upper_raw);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_360_ROM, r->hw_lower_raw);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_360_ROM, r->hw_upper_raw);
    TEST_ASSERT_FLOAT_WITHIN(PARAMS.settle_tol, wrap_rotary(sim_pos, FULL_TURN), r->final_raw);

    // Went at least a full turn (plus margin) down, and only seeking lower
    TEST_ASSERT_TRUE(2000.0f - sim_pos >= FULL_TURN + PARAMS.full_turn_margin);
    TEST_ASSERT_EQUAL_INT(2, phase_count);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, phase_log[0]);
}

void test_timeout_fails_with_a_warning(void) {
    stuck = true;
    start_homing();
    uint64_t start = now_us;
    run_until_finished(40000);

    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);
    TEST_ASSERT_TRUE(now_us - start > PARAMS.timeout_us);
    TEST_ASSERT_TRUE(now_us - start <= PARAMS.timeout_us + 2 * DT_US);
    TEST_ASSERT_FALSE(last.drive_enabled);
    TEST_ASSERT_TRUE(last.warning_changed);
    TEST_ASSERT_EQUAL(FAULT_SOURCE_HOMING, last.warning.source);
    TEST_ASSERT_EQUAL_HEX32(warning_bit_mask(opcomms_intcomm_WarningBit_PAN_HOMING_FAILED),
                            last.warning.warning_mask);
    TEST_ASSERT_EQUAL_HEX32(0, last.warning.fault_mask);
}

void test_warning_clears_when_the_next_run_starts(void) {
    stuck = true;
    start_homing();
    run_until_finished(40000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);

    // FAILED is kept after leaving HOMING
    mode = opcomms_intcomm_GimbalMode_FREE;
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, step().phase);
    TEST_ASSERT_FALSE(last.warning_changed);

    stuck = false;
    start_homing();
    step();
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, last.phase);
    TEST_ASSERT_TRUE(last.warning_changed);
    TEST_ASSERT_EQUAL_HEX32(0, last.warning.warning_mask);
}

void test_switches_too_close_fail(void) {
    lower_sw = 1950.0f;
    upper_sw = 2100.0f;  // 150 apart, less than min_rom
    start_homing();
    run_until_finished(30000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);
}

void test_switch_that_never_releases_fails(void) {
    lower_stuck_pressed = true;
    start_homing();
    run_until_finished(30000);

    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_CLEAR_LOWER, phase_log[phase_count - 2]);
    TEST_ASSERT_TRUE(sim_pos - 2000.0f <= PARAMS.max_clear_dist + 5.0f);
}

void test_lower_switch_but_no_upper_fails(void) {
    // Lower switch found straight away, then nothing above it for a full turn
    sim_pos = 1999.0f;
    lower_sw = 1999.0f;
    upper_sw = 1.0e9f;
    start_homing();
    run_until_finished(40000);

    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_UPPER, phase_log[phase_count - 2]);
}

void test_starting_on_the_lower_switch_finds_it_there(void) {
    sim_pos = 1000.0f;
    start_homing();
    step();
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_CLEAR_LOWER, last.phase);
    TEST_ASSERT_TRUE(last.drive_enabled);  // Holding where it found the switch
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1000.0f, last.target_raw);

    run_until_finished(30000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 1000.0f, last.event.result.hw_lower_raw);
}

void test_tuned_homing_speed_applies_from_the_next_run(void) {
    start_homing();
    homing_input_t in = {
        .mode = mode, .seq = seq, .measured_raw = 2000.0f, .dt_sec = DT_S,
        .now_us = now_us, .seek_vel = 100.0f, .accel = 100000.0f,
    };
    homing_output_t out = {0};
    for (int i = 0; i < 50; i++) {
        out = homing_module_step(opcomms_intcomm_Axis_PAN, &in);
        in.now_us += DT_US;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -100.0f, out.velocity_raw);

    // Changing it mid-run does nothing until the next run
    in.seek_vel = 300.0f;
    out = homing_module_step(opcomms_intcomm_Axis_PAN, &in);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -100.0f, out.velocity_raw);

    in.seq++;
    for (int i = 0; i < 50; i++) {
        out = homing_module_step(opcomms_intcomm_Axis_PAN, &in);
        in.now_us += DT_US;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -300.0f, out.velocity_raw);
}

void test_axis_without_params_fails_without_driving(void) {
    homing_module_init(opcomms_intcomm_Axis_PAN, NULL);
    start_homing();
    TEST_ASSERT_FALSE(step().drive_enabled);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, last.phase);
}

void test_axes_home_independently(void) {
    homing_module_init(opcomms_intcomm_Axis_TILT, &PARAMS);
    start_homing();
    for (int i = 0; i < 100; i++) {
        step();
    }
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, last.phase);

    // Tilt, stepped on its own, reports its own phase and warnings
    homing_input_t in = {
        .mode = mode, .seq = seq, .measured_raw = 100.0f, .dt_sec = DT_S, .now_us = now_us,
    };
    homing_output_t tilt = homing_module_step(opcomms_intcomm_Axis_TILT, &in);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, tilt.phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Axis_TILT, tilt.event.axis);

    in.now_us += PARAMS.timeout_us + DT_US;
    tilt = homing_module_step(opcomms_intcomm_Axis_TILT, &in);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, tilt.phase);
    TEST_ASSERT_EQUAL_HEX32(warning_bit_mask(opcomms_intcomm_WarningBit_TILT_HOMING_FAILED),
                            tilt.warning.warning_mask);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Axis_TILT, tilt.warning.axis);

    // Pan carries on
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, step().phase);
}

void test_leaving_homing_mid_run_aborts_to_idle(void) {
    start_homing();
    for (int i = 0; i < 100; i++) {
        step();
    }
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, last.phase);

    mode = opcomms_intcomm_GimbalMode_FREE;
    step();
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, last.phase);
    TEST_ASSERT_FALSE(last.drive_enabled);
    TEST_ASSERT_FALSE(last.warning_changed);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, phase_log[phase_count - 1]);
}

void test_fault_turns_the_drive_off_and_pauses_the_run(void) {
    start_homing();
    for (int i = 0; i < 100; i++) {
        step();
    }
    float pos = sim_pos;

    fault_active = true;
    for (int i = 0; i < 100; i++) {
        TEST_ASSERT_FALSE(step().drive_enabled);
    }
    TEST_ASSERT_EQUAL_FLOAT(pos, sim_pos);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, last.phase);
}

void test_new_seq_restarts_after_done(void) {
    start_homing();
    run_until_finished(30000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);

    // Straight from DONE (FREE never seen) still starts again
    phase_count = 0;
    seq++;
    step();
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, last.phase);
    TEST_ASSERT_TRUE(last.event_pending);
    TEST_ASSERT_EQUAL_UINT32(seq, last.event.seq);

    run_until_finished(30000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, last.phase);
}

void test_event_is_offered_until_sent(void) {
    start_homing();
    homing_input_t in = {
        .mode = mode, .seq = seq, .measured_raw = 2000.0f, .dt_sec = DT_S, .now_us = now_us,
    };
    homing_output_t out = homing_module_step(opcomms_intcomm_Axis_PAN, &in);
    TEST_ASSERT_TRUE(out.event_pending);

    in.now_us += DT_US;
    out = homing_module_step(opcomms_intcomm_Axis_PAN, &in);
    TEST_ASSERT_TRUE(out.event_pending);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER, out.event.phase);

    homing_module_event_sent(opcomms_intcomm_Axis_PAN, &out.event);
    in.now_us += DT_US;
    TEST_ASSERT_FALSE(homing_module_step(opcomms_intcomm_Axis_PAN, &in).event_pending);
}

void test_phase_lookup_predicts_this_cycle(void) {
    opcomms_intcomm_Axis pan = opcomms_intcomm_Axis_PAN;
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE,
                      homing_module_phase(pan, opcomms_intcomm_GimbalMode_FREE, 0));
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER,
                      homing_module_phase(pan, opcomms_intcomm_GimbalMode_HOMING, 1));

    start_homing();
    run_until_finished(30000);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE,
                      homing_module_phase(pan, opcomms_intcomm_GimbalMode_HOMING, seq));
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_LOWER,
                      homing_module_phase(pan, opcomms_intcomm_GimbalMode_HOMING, seq + 1));

    // Mid-run, leaving HOMING aborts
    seq++;
    for (int i = 0; i < 10; i++) {
        step();
    }
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE,
                      homing_module_phase(pan, opcomms_intcomm_GimbalMode_FREE, seq));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_nothing_happens_until_homing_is_commanded);
    RUN_TEST(test_full_run_goes_through_every_phase_in_order);
    RUN_TEST(test_done_reports_limits_and_settles_in_the_middle);
    RUN_TEST(test_done_keeps_holding_the_middle_until_free);
    RUN_TEST(test_ready_axis_holds_until_finished);
    RUN_TEST(test_finish_does_nothing_unless_ready);
    RUN_TEST(test_knocked_off_the_middle_is_no_longer_ready);
    RUN_TEST(test_starting_on_the_lower_switch_finds_it_there);
    RUN_TEST(test_limits_across_the_encoder_zero);
    RUN_TEST(test_switch_trip_holds_the_trip_angle_then_moves_off);
    RUN_TEST(test_a_failed_run_turns_the_drive_off);
    RUN_TEST(test_seek_accelerates_from_rest);
    RUN_TEST(test_seek_target_never_leads_too_far);
    RUN_TEST(test_full_turn_without_a_switch_is_continuous);
    RUN_TEST(test_timeout_fails_with_a_warning);
    RUN_TEST(test_warning_clears_when_the_next_run_starts);
    RUN_TEST(test_switches_too_close_fail);
    RUN_TEST(test_switch_that_never_releases_fails);
    RUN_TEST(test_lower_switch_but_no_upper_fails);
    RUN_TEST(test_tuned_homing_speed_applies_from_the_next_run);
    RUN_TEST(test_axis_without_params_fails_without_driving);
    RUN_TEST(test_axes_home_independently);
    RUN_TEST(test_leaving_homing_mid_run_aborts_to_idle);
    RUN_TEST(test_fault_turns_the_drive_off_and_pauses_the_run);
    RUN_TEST(test_new_seq_restarts_after_done);
    RUN_TEST(test_event_is_offered_until_sent);
    RUN_TEST(test_phase_lookup_predicts_this_cycle);
    return UNITY_END();
}

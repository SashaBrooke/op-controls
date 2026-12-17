#include "unity.h"
#include "controls/limit_module.h"
#include "hardware_configuration.h"

// Limit switches are active low
static bool lower_pressed;
static bool upper_pressed;

bool gpio_get(unsigned int gpio) {
    if (gpio == PAN_LOWER_LIMIT_PIN) return !lower_pressed;
    if (gpio == PAN_UPPER_LIMIT_PIN) return !upper_pressed;
    return true;
}

void setUp(void) {
    lower_pressed = false;
    upper_pressed = false;
    limit_module_init();
}

void tearDown(void) {}

static limit_status_t step(opcomms_intcomm_GimbalMode mode, opcomms_intcomm_HomingPhase phase) {
    return limit_module_step(opcomms_intcomm_Axis_PAN, mode, phase, 1000);
}

static limit_status_t step_homing(opcomms_intcomm_HomingPhase phase) {
    return step(opcomms_intcomm_GimbalMode_HOMING, phase);
}

static const uint32_t LOWER = 1U << opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT;
static const uint32_t UPPER = 1U << opcomms_intcomm_FaultBit_PAN_UPPER_LIMIT;

static limit_status_t step_armed(void) {
    return step(opcomms_intcomm_GimbalMode_ARMED, opcomms_intcomm_HomingPhase_IDLE);
}

void test_armed_lower_limit_raises_fault_event(void) {
    lower_pressed = true;
    limit_status_t status = step_armed();

    TEST_ASSERT_TRUE(status.fault_latched);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(fault_bit_mask(opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT), status.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(status.fault_mask, status.fault.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(0, status.fault.warning_mask);
    TEST_ASSERT_EQUAL(FAULT_SOURCE_CONTROL, status.fault.source);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Axis_PAN, status.fault.axis);
    TEST_ASSERT_EQUAL_UINT64(1000, status.fault.timestamp_us);
}

void test_armed_upper_limit_sets_upper_bit(void) {
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(fault_bit_mask(opcomms_intcomm_FaultBit_PAN_UPPER_LIMIT),
                            step_armed().fault_mask);
}

void test_free_mode_ignores_pressed_switches(void) {
    lower_pressed = true;
    upper_pressed = true;
    limit_status_t status = step(opcomms_intcomm_GimbalMode_FREE, opcomms_intcomm_HomingPhase_IDLE);

    TEST_ASSERT_TRUE(status.at_lower);
    TEST_ASSERT_TRUE(status.at_upper);
    TEST_ASSERT_FALSE(status.fault_latched);
    TEST_ASSERT_FALSE(status.mask_changed);
}

void test_fault_stays_latched_until_free(void) {
    lower_pressed = true;
    limit_status_t first = step_armed();
    limit_module_fault_sent(opcomms_intcomm_Axis_PAN, &first.fault);
    lower_pressed = false;

    limit_status_t status = step_armed();
    TEST_ASSERT_TRUE(status.fault_latched);
    TEST_ASSERT_FALSE(status.mask_changed);

    status = step(opcomms_intcomm_GimbalMode_FREE, opcomms_intcomm_HomingPhase_IDLE);
    TEST_ASSERT_FALSE(status.fault_latched);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, status.fault.fault_mask);
}

void test_event_is_offered_until_sent(void) {
    lower_pressed = true;
    TEST_ASSERT_TRUE(step_armed().mask_changed);

    // Not sent (queue full), so it is offered again
    limit_status_t status = step_armed();
    TEST_ASSERT_TRUE(status.mask_changed);

    limit_module_fault_sent(opcomms_intcomm_Axis_PAN, &status.fault);
    TEST_ASSERT_FALSE(step_armed().mask_changed);
}

void test_homing_only_faults_on_the_opposite_switch(void) {
    lower_pressed = true;
    TEST_ASSERT_FALSE(step(opcomms_intcomm_GimbalMode_HOMING,
                           opcomms_intcomm_HomingPhase_SEEK_LOWER).fault_latched);

    lower_pressed = false;
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(
        fault_bit_mask(opcomms_intcomm_FaultBit_PAN_UPPER_LIMIT),
        step(opcomms_intcomm_GimbalMode_HOMING, opcomms_intcomm_HomingPhase_SEEK_LOWER).fault_mask);

    limit_module_init();
    TEST_ASSERT_FALSE(step(opcomms_intcomm_GimbalMode_HOMING,
                           opcomms_intcomm_HomingPhase_SEEK_UPPER).fault_latched);

    upper_pressed = false;
    lower_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(
        fault_bit_mask(opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT),
        step(opcomms_intcomm_GimbalMode_HOMING, opcomms_intcomm_HomingPhase_SEEK_UPPER).fault_mask);
}

void test_clearing_phases_fault_on_the_opposite_switch(void) {
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(UPPER, step_homing(opcomms_intcomm_HomingPhase_CLEAR_LOWER).fault_mask);

    limit_module_init();
    upper_pressed = false;
    lower_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(LOWER, step_homing(opcomms_intcomm_HomingPhase_CLEAR_UPPER).fault_mask);
}

void test_clearing_phases_allow_the_switch_being_cleared(void) {
    lower_pressed = true;
    TEST_ASSERT_FALSE(step_homing(opcomms_intcomm_HomingPhase_CLEAR_LOWER).fault_latched);

    lower_pressed = false;
    upper_pressed = true;
    TEST_ASSERT_FALSE(step_homing(opcomms_intcomm_HomingPhase_CLEAR_UPPER).fault_latched);
}

void test_seeking_middle_faults_on_either_switch(void) {
    lower_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(LOWER, step_homing(opcomms_intcomm_HomingPhase_SEEK_MIDDLE).fault_mask);

    limit_module_init();
    lower_pressed = false;
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(UPPER, step_homing(opcomms_intcomm_HomingPhase_SEEK_MIDDLE).fault_mask);
}

void test_done_faults_on_either_switch(void) {
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(UPPER, step_homing(opcomms_intcomm_HomingPhase_DONE).fault_mask);
}

void test_homing_while_not_driving_ignores_one_switch(void) {
    lower_pressed = true;
    TEST_ASSERT_FALSE(step_homing(opcomms_intcomm_HomingPhase_IDLE).fault_latched);
    TEST_ASSERT_FALSE(step_homing(opcomms_intcomm_HomingPhase_FAILED).fault_latched);
}

void test_both_switches_at_once_always_fault(void) {
    lower_pressed = true;
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(LOWER | UPPER, step_homing(opcomms_intcomm_HomingPhase_SEEK_LOWER).fault_mask);

    limit_module_init();
    TEST_ASSERT_EQUAL_HEX32(LOWER | UPPER, step_homing(opcomms_intcomm_HomingPhase_IDLE).fault_mask);
}

void test_run_starting_on_the_lower_switch_is_not_a_fault(void) {
    // A run starts in SEEK_LOWER: the lower switch is simply found
    lower_pressed = true;
    TEST_ASSERT_FALSE(step_homing(opcomms_intcomm_HomingPhase_SEEK_LOWER).fault_latched);
}

void test_run_starting_on_the_upper_switch_faults(void) {
    upper_pressed = true;
    TEST_ASSERT_EQUAL_HEX32(UPPER, step_homing(opcomms_intcomm_HomingPhase_SEEK_LOWER).fault_mask);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_armed_lower_limit_raises_fault_event);
    RUN_TEST(test_armed_upper_limit_sets_upper_bit);
    RUN_TEST(test_free_mode_ignores_pressed_switches);
    RUN_TEST(test_fault_stays_latched_until_free);
    RUN_TEST(test_event_is_offered_until_sent);
    RUN_TEST(test_homing_only_faults_on_the_opposite_switch);
    RUN_TEST(test_clearing_phases_fault_on_the_opposite_switch);
    RUN_TEST(test_clearing_phases_allow_the_switch_being_cleared);
    RUN_TEST(test_seeking_middle_faults_on_either_switch);
    RUN_TEST(test_done_faults_on_either_switch);
    RUN_TEST(test_homing_while_not_driving_ignores_one_switch);
    RUN_TEST(test_both_switches_at_once_always_fault);
    RUN_TEST(test_run_starting_on_the_lower_switch_is_not_a_fault);
    RUN_TEST(test_run_starting_on_the_upper_switch_faults);
    return UNITY_END();
}

#include "unity.h"
#include "health/stall_detection.h"
#include "software_configuration.h"

#define CONTROL_US (CONTROL_STALL_TIMEOUT_US + 1)
#define HEALTH_US  (HEALTH_HEARTBEAT_TIMEOUT_US + 1)

static stall_detector_t det;

void setUp(void) {
    det = (stall_detector_t){0};
}

void tearDown(void) {}

static uint32_t control_bit(void) {
    return fault_bit_mask(opcomms_intcomm_FaultBit_CONTROL_LOOP_STALL);
}

static uint32_t health_bit(void) {
    return fault_bit_mask(opcomms_intcomm_FaultBit_HEALTH_MANAGER_STALL);
}

static stall_status_t armed(uint32_t heartbeat, uint64_t now_us) {
    return health_stall_step(&det, opcomms_intcomm_GimbalMode_ARMED, heartbeat, now_us);
}

void test_control_progress_does_not_fault(void) {
    for (uint32_t i = 0; i < 5; i++) {
        stall_status_t status = control_stall_step(&det, i, i * CONTROL_STALL_TIMEOUT_US);
        TEST_ASSERT_FALSE(status.stalled);
        TEST_ASSERT_FALSE(status.mask_changed);
    }
}

void test_control_stall_raises_once_then_clears_on_recovery(void) {
    control_stall_step(&det, 1, 0);
    stall_status_t status = control_stall_step(&det, 1, CONTROL_US);

    TEST_ASSERT_TRUE(status.stalled);
    TEST_ASSERT_EQUAL_HEX32(control_bit(), status.fault.fault_mask);
    TEST_ASSERT_EQUAL(FAULT_SOURCE_RTOS_CONTROL, status.fault.source);
    stall_fault_sent(&det, &status.fault);
    TEST_ASSERT_FALSE(control_stall_step(&det, 1, CONTROL_US + 1).mask_changed);

    status = control_stall_step(&det, 2, CONTROL_US + 2);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, status.fault.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(0, status.fault.raised_fault_mask);
}

void test_control_stall_that_ends_before_queueing_is_still_reported(void) {
    control_stall_step(&det, 1, 0);
    control_stall_step(&det, 1, CONTROL_US); // Queue full
    stall_status_t status = control_stall_step(&det, 2, CONTROL_US + 1);

    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(control_bit(), status.fault.raised_fault_mask);
}

void test_missed_control_stall_is_reported_as_raised_only(void) {
    control_stall_step(&det, 1, 0);
    control_stall_report_missed(&det);
    stall_status_t status = control_stall_step(&det, 2, 1);

    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, status.fault.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(control_bit(), status.fault.raised_fault_mask);
}

void test_only_an_unseen_unplanned_gap_counts_as_missed(void) {
    TEST_ASSERT_TRUE(control_stall_was_missed(CONTROL_US, false, false));
    TEST_ASSERT_FALSE(control_stall_was_missed(CONTROL_STALL_TIMEOUT_US, false, false));
    TEST_ASSERT_FALSE(control_stall_was_missed(CONTROL_US, true, false));  // Flash write
    TEST_ASSERT_FALSE(control_stall_was_missed(CONTROL_US, false, true));  // Already reported
}

void test_advancing_health_heartbeat_does_not_fault(void) {
    for (uint32_t beat = 0; beat < 5; beat++) {
        TEST_ASSERT_EQUAL_HEX32(0, armed(beat, beat * HEALTH_HEARTBEAT_TIMEOUT_US).fault_mask);
    }
}

void test_health_stall_faults_and_stays_latched(void) {
    armed(7, 0);
    stall_status_t status = armed(7, HEALTH_US);

    TEST_ASSERT_EQUAL_HEX32(health_bit(), status.fault.fault_mask);
    TEST_ASSERT_EQUAL(FAULT_SOURCE_RTOS_HEALTH, status.fault.source);

    // The health manager recovering does not clear it while still armed
    TEST_ASSERT_EQUAL_HEX32(health_bit(), armed(8, HEALTH_US + 1).fault_mask);
}

void test_free_mode_clears_health_stall_but_still_reports_it(void) {
    armed(7, 0);
    armed(7, HEALTH_US); // Not sent

    stall_status_t status = health_stall_step(&det, opcomms_intcomm_GimbalMode_FREE, 8, HEALTH_US + 1);
    TEST_ASSERT_EQUAL_HEX32(0, status.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(health_bit(), status.fault.raised_fault_mask);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_control_progress_does_not_fault);
    RUN_TEST(test_control_stall_raises_once_then_clears_on_recovery);
    RUN_TEST(test_control_stall_that_ends_before_queueing_is_still_reported);
    RUN_TEST(test_missed_control_stall_is_reported_as_raised_only);
    RUN_TEST(test_only_an_unseen_unplanned_gap_counts_as_missed);
    RUN_TEST(test_advancing_health_heartbeat_does_not_fault);
    RUN_TEST(test_health_stall_faults_and_stays_latched);
    RUN_TEST(test_free_mode_clears_health_stall_but_still_reports_it);
    return UNITY_END();
}

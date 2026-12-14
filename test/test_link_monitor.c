#include "unity.h"
#include "comms/link_monitor.h"
#include "software_configuration.h"

static link_monitor_t mon;

void setUp(void) {
    link_monitor_init(&mon, 0);
}

void tearDown(void) {}

static uint32_t down_bit(void) {
    return warning_bit_mask(opcomms_intcomm_WarningBit_COMMS_LINK_DOWN);
}

static uint32_t lost_bit(void) {
    return fault_bit_mask(opcomms_intcomm_FaultBit_COMMS_LINK_LOST);
}

/* Steps and, if there is an event, marks it queued */
static link_status_t step_sent(bool up, uint64_t now_us) {
    link_status_t status = link_monitor_step(&mon, up, now_us);
    if (status.mask_changed) {
        link_monitor_event_sent(&mon, &status.event);
    }
    return status;
}

void test_link_up_raises_nothing(void) {
    for (uint64_t t = 0; t < 10 * LINK_LOST_FAULT_US; t += 10000) {
        TEST_ASSERT_FALSE(link_monitor_step(&mon, true, t).mask_changed);
    }
}

void test_short_dropout_raises_nothing(void) {
    step_sent(true, 0);
    TEST_ASSERT_FALSE(step_sent(false, LINK_DOWN_WARNING_US - 1).mask_changed);
    TEST_ASSERT_FALSE(step_sent(true, LINK_DOWN_WARNING_US).mask_changed);
}

void test_warning_then_fault_then_both_clear(void) {
    step_sent(true, 0);

    link_status_t status = step_sent(false, LINK_DOWN_WARNING_US);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL(FAULT_SOURCE_COMMS, status.event.source);
    TEST_ASSERT_EQUAL_HEX32(down_bit(), status.event.warning_mask);
    TEST_ASSERT_EQUAL_HEX32(0, status.event.fault_mask);

    TEST_ASSERT_FALSE(step_sent(false, LINK_DOWN_WARNING_US + 1).mask_changed);

    status = step_sent(false, LINK_LOST_FAULT_US);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(down_bit(), status.event.warning_mask);
    TEST_ASSERT_EQUAL_HEX32(lost_bit(), status.event.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(lost_bit(), status.event.raised_fault_mask);

    TEST_ASSERT_FALSE(step_sent(false, 2 * LINK_LOST_FAULT_US).mask_changed);

    status = step_sent(true, 2 * LINK_LOST_FAULT_US + 1);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, status.event.warning_mask);
    TEST_ASSERT_EQUAL_HEX32(0, status.event.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(0, status.event.raised_fault_mask);
}

void test_no_host_from_boot_is_a_lost_link(void) {
    link_status_t status = step_sent(false, LINK_LOST_FAULT_US);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(lost_bit(), status.event.fault_mask);
}

void test_loss_that_ends_before_queueing_is_still_reported(void) {
    step_sent(true, 0);
    link_monitor_step(&mon, false, LINK_LOST_FAULT_US); // Queue full

    link_status_t status = link_monitor_step(&mon, true, LINK_LOST_FAULT_US + 1);
    TEST_ASSERT_TRUE(status.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, status.event.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(lost_bit(), status.event.raised_fault_mask);
    TEST_ASSERT_EQUAL_HEX32(down_bit(), status.event.raised_warning_mask);
    link_monitor_event_sent(&mon, &status.event);

    TEST_ASSERT_FALSE(link_monitor_step(&mon, true, LINK_LOST_FAULT_US + 2).mask_changed);
}

void test_link_returning_restarts_the_timer(void) {
    step_sent(false, LINK_DOWN_WARNING_US); // Warning raised
    step_sent(true, LINK_DOWN_WARNING_US + 1);

    // Down again: timed from the last up, not from boot
    link_status_t status = step_sent(false, LINK_LOST_FAULT_US);
    TEST_ASSERT_FALSE(status.mask_changed);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_link_up_raises_nothing);
    RUN_TEST(test_short_dropout_raises_nothing);
    RUN_TEST(test_warning_then_fault_then_both_clear);
    RUN_TEST(test_no_host_from_boot_is_a_lost_link);
    RUN_TEST(test_loss_that_ends_before_queueing_is_still_reported);
    RUN_TEST(test_link_returning_restarts_the_timer);
    return UNITY_END();
}

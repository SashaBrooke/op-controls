#include "unity.h"
#include "health/health_monitor.h"
#include "software_configuration.h"

void setUp(void) {
    health_monitor_reset();
}

void tearDown(void) {}

// Records the event and returns the disarm decision for it
static bool record(fault_source_e source, opcomms_intcomm_Axis axis,
                   uint32_t warning_mask, uint32_t fault_mask) {
    fault_event_t evt = {
        .source       = source,
        .axis         = axis,
        .warning_mask = warning_mask,
        .fault_mask   = fault_mask,
    };
    health_monitor_record(&evt);
    return health_monitor_should_disarm(&evt);
}

void test_warning_alone_does_not_disarm(void) {
    TEST_ASSERT_FALSE(record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN,
                             warning_bit_mask(opcomms_intcomm_WarningBit_PAN_MAG_LOW), 0));

    uint32_t warnings = health_monitor_get_active_warnings();
    TEST_ASSERT_TRUE(warning_is_active(warnings, opcomms_intcomm_WarningBit_PAN_MAG_LOW));
    TEST_ASSERT_FALSE(warning_is_active(warnings, opcomms_intcomm_WarningBit_PAN_MAG_HIGH));
    TEST_ASSERT_EQUAL_HEX32(0, health_monitor_get_active_faults());
}

void test_any_fault_disarms(void) {
    for (int bit = _opcomms_intcomm_FaultBit_MIN; bit <= _opcomms_intcomm_FaultBit_MAX; bit++) {
        TEST_ASSERT_TRUE(record(FAULT_SOURCE_CONTROL, opcomms_intcomm_Axis_PAN,
                                0, fault_bit_mask((opcomms_intcomm_FaultBit)bit)));
    }
}

void test_axes_sharing_a_source_do_not_overwrite_each_other(void) {
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN,
           0, fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL));
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_TILT,
           0, fault_bit_mask(opcomms_intcomm_FaultBit_TILT_ENCODER_FAIL));

    uint32_t faults = health_monitor_get_active_faults();
    TEST_ASSERT_TRUE(fault_is_active(faults, opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL));
    TEST_ASSERT_TRUE(fault_is_active(faults, opcomms_intcomm_FaultBit_TILT_ENCODER_FAIL));

    // Clearing tilt leaves pan active
    TEST_ASSERT_FALSE(record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_TILT, 0, 0));
    faults = health_monitor_get_active_faults();
    TEST_ASSERT_TRUE(fault_is_active(faults, opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL));
    TEST_ASSERT_FALSE(fault_is_active(faults, opcomms_intcomm_FaultBit_TILT_ENCODER_FAIL));
}

void test_sources_are_tracked_separately(void) {
    record(FAULT_SOURCE_CONTROL, opcomms_intcomm_Axis_PAN,
           0, fault_bit_mask(opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT));
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN, 0, 0);

    TEST_ASSERT_EQUAL_HEX32(fault_bit_mask(opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT),
                            health_monitor_get_active_faults());
}

void test_report_keeps_a_fault_that_cleared_within_the_burst(void) {
    uint32_t bit = fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL);
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN, 0, bit);
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN, 0, 0);

    opcomms_intcomm_FaultReport report;
    TEST_ASSERT_TRUE(health_monitor_get_report(&report, 0));
    TEST_ASSERT_EQUAL_HEX32(0, report.active_faults);
    TEST_ASSERT_EQUAL_HEX32(bit, report.raised_faults);
}

void test_raised_resets_only_once_the_report_is_sent(void) {
    uint32_t bit = fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL);
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN, 0, bit);
    record(FAULT_SOURCE_ENCODER, opcomms_intcomm_Axis_PAN, 0, 0);

    // TX full: still pending
    opcomms_intcomm_FaultReport report;
    TEST_ASSERT_TRUE(health_monitor_get_report(&report, 0));
    TEST_ASSERT_TRUE(health_monitor_get_report(&report, 0));
    TEST_ASSERT_EQUAL_HEX32(bit, report.raised_faults);

    health_monitor_report_sent(0);
    TEST_ASSERT_FALSE(health_monitor_get_report(&report, 0));
    TEST_ASSERT_EQUAL_HEX32(0, report.raised_faults);
}

void test_fault_raised_and_cleared_before_queueing_still_disarms(void) {
    fault_event_t evt = {
        .source            = FAULT_SOURCE_ENCODER,
        .raised_fault_mask = fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL),
    };
    TEST_ASSERT_TRUE(health_monitor_should_disarm(&evt));
}

void test_report_repeats_at_a_fixed_rate_without_changes(void) {
    uint32_t bit = warning_bit_mask(opcomms_intcomm_WarningBit_WATCHDOG_REBOOT);
    record(FAULT_SOURCE_BOOT, opcomms_intcomm_Axis_PAN, bit, 0);

    opcomms_intcomm_FaultReport report;
    health_monitor_report_sent(5000);
    TEST_ASSERT_FALSE(health_monitor_get_report(&report, 5000 + HEALTH_REPORT_PERIOD_MS - 1));
    TEST_ASSERT_TRUE(health_monitor_get_report(&report, 5000 + HEALTH_REPORT_PERIOD_MS));
    TEST_ASSERT_EQUAL_HEX32(bit, report.active_warnings);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_warning_alone_does_not_disarm);
    RUN_TEST(test_any_fault_disarms);
    RUN_TEST(test_axes_sharing_a_source_do_not_overwrite_each_other);
    RUN_TEST(test_sources_are_tracked_separately);
    RUN_TEST(test_report_keeps_a_fault_that_cleared_within_the_burst);
    RUN_TEST(test_raised_resets_only_once_the_report_is_sent);
    RUN_TEST(test_fault_raised_and_cleared_before_queueing_still_disarms);
    RUN_TEST(test_report_repeats_at_a_fixed_rate_without_changes);
    return UNITY_END();
}

#include "unity.h"
#include "controls/sensor_module.h"

extern int32_t mock_as5600_raw_angle;

static gimbal_t gimbal;

void setUp(void) {
    mock_as5600_raw_angle = 100;
    sensor_module_init();
}

void tearDown(void) {}

static sensor_reading_t step(void) {
    return sensor_module_step(opcomms_intcomm_Axis_PAN, &gimbal, 1000);
}

void test_good_read_is_healthy(void) {
    sensor_reading_t reading = step();

    TEST_ASSERT_TRUE(reading.healthy);
    TEST_ASSERT_FALSE(reading.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, reading.fault_mask);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100.0f, reading.raw_angle);
}

void test_failed_read_raises_event_until_sent_and_holds_last_angle(void) {
    step();
    mock_as5600_raw_angle = -1;
    sensor_reading_t reading = step();

    TEST_ASSERT_FALSE(reading.healthy);
    TEST_ASSERT_TRUE(reading.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL),
                            reading.fault.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(0, reading.fault.warning_mask);
    TEST_ASSERT_EQUAL(FAULT_SOURCE_ENCODER, reading.fault.source);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Axis_PAN, reading.fault.axis);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100.0f, reading.raw_angle);

    // Offered again until sent
    reading = step();
    TEST_ASSERT_TRUE(reading.mask_changed);
    sensor_module_fault_sent(opcomms_intcomm_Axis_PAN, &reading.fault);
    TEST_ASSERT_FALSE(step().mask_changed);
}

void test_recovery_raises_cleared_event(void) {
    mock_as5600_raw_angle = -1;
    sensor_reading_t failed = step();
    sensor_module_fault_sent(opcomms_intcomm_Axis_PAN, &failed.fault);
    mock_as5600_raw_angle = 200;
    sensor_reading_t reading = step();

    TEST_ASSERT_TRUE(reading.healthy);
    TEST_ASSERT_TRUE(reading.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, reading.fault.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(0, reading.fault.raised_fault_mask);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 200.0f, reading.raw_angle);
}

void test_failure_that_clears_before_queueing_is_still_reported(void) {
    mock_as5600_raw_angle = -1;
    step(); // Not sent
    mock_as5600_raw_angle = 100;
    sensor_reading_t reading = step();

    TEST_ASSERT_TRUE(reading.mask_changed);
    TEST_ASSERT_EQUAL_HEX32(0, reading.fault.fault_mask);
    TEST_ASSERT_EQUAL_HEX32(fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL),
                            reading.fault.raised_fault_mask);

    sensor_module_fault_sent(opcomms_intcomm_Axis_PAN, &reading.fault);
    TEST_ASSERT_FALSE(step().mask_changed);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_good_read_is_healthy);
    RUN_TEST(test_failed_read_raises_event_until_sent_and_holds_last_angle);
    RUN_TEST(test_recovery_raises_cleared_event);
    RUN_TEST(test_failure_that_clears_before_queueing_is_still_reported);
    return UNITY_END();
}

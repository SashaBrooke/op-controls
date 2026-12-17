#include "unity.h"
#include "gimbal/gimbal_state.h"

void setUp(void) {}
void tearDown(void) {}

void test_setup_gimbal_state_defaults(void) {
    gimbal_state_t state = {0};
    state.gimbal_mode = opcomms_intcomm_GimbalMode_ARMED; // Poison before setup

    setup_gimbal_state(&state);

    TEST_ASSERT_TRUE(state.saved_configuration);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, state.gimbal_mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, state.axes[opcomms_intcomm_Axis_PAN].position);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)GIMBAL_DEFAULT_UNSET_ROM, state.axes[opcomms_intcomm_Axis_PAN].position_setpoint);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)GIMBAL_DEFAULT_UNSET_ROM, state.axes[opcomms_intcomm_Axis_PAN].lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)GIMBAL_DEFAULT_UNSET_ROM, state.axes[opcomms_intcomm_Axis_PAN].upper_limit);
    TEST_ASSERT_TRUE(gimbal_axis_present(opcomms_intcomm_Axis_PAN));
    TEST_ASSERT_FALSE(gimbal_axis_present(opcomms_intcomm_Axis_TILT));
    TEST_ASSERT_FALSE(gimbal_state_limits_set(&state));
    TEST_ASSERT_TRUE(state.streaming);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT16(GIMBAL_MIN_STREAM_RATE_HZ, state.stream_rate);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_setup_gimbal_state_defaults);
    return UNITY_END();
}

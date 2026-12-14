#include <math.h>
#include "unity.h"
#include "health/health_monitor.h"
#include "comms/command.h"
#include "sensors/as5600.h"

extern bool mock_config_saved;
extern gimbal_configuration_t mock_last_saved_config;

static gimbal_t gimbal;

void setUp(void) {
    gimbal = (gimbal_t){0};
    setup_gimbal_state(&gimbal.state);

    pid_params_t default_params = {
        .Kp = 1.5f, .Ki = 0.25f, .Kd = 0.05f, .tau = 0.02f,
        .outLimMin = -100.0f, .outLimMax = 100.0f,
        .intLimMin = -50.0f, .intLimMax = 50.0f
    };
    gimbal.config.pan_pid_params = default_params;
    gimbal.state.pan_pid_params  = default_params;
    gimbal.engine.pan_position_controller = pid_setup(default_params, 4096.0f);
    gimbal.state.pan_position = 0.0f;

    health_monitor_reset();
    mock_config_saved = false;
    mock_last_saved_config = (gimbal_configuration_t){0};
}

void tearDown(void) {}

void test_arm_and_free_lifecycle(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    opcomms_intcomm_Ack ack;

    // Arming before soft limits are set must fail
    cmd.packet_id = 1;
    cmd.which_cmd = opcomms_intcomm_Command_system_action_tag;
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_GIMBAL_ARM;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_UNSET_LIMITS, ack.code);

    // Arming outside limits must fail
    gimbal.state.pan_lower_limit = 1000.0f;
    gimbal.state.pan_upper_limit = 2000.0f;
    gimbal.state.pan_position = 2500.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OUT_OF_LIMITS, ack.code);

    // Arming inside limits succeeds and locks setpoint to current raw position
    gimbal.state.pan_position = 1450.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_ARMED, gimbal.state.gimbal_mode);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1450.0f, gimbal.state.pan_position_setpoint);

    // Transition back to FREE
    cmd.packet_id = 2;
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_GIMBAL_FREE;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, gimbal.state.gimbal_mode);
}

void test_arm_rejected_while_a_fault_is_active(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    opcomms_intcomm_Ack ack;
    cmd.which_cmd = opcomms_intcomm_Command_system_action_tag;
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_GIMBAL_ARM;

    gimbal.state.pan_lower_limit = 1000.0f;
    gimbal.state.pan_upper_limit = 2000.0f;
    gimbal.state.pan_position = 1500.0f;
    fault_event_t evt = {
        .source     = FAULT_SOURCE_ENCODER,
        .fault_mask = fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL),
    };
    health_monitor_record(&evt);

    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_FAULTS_ACTIVE, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, gimbal.state.gimbal_mode);

    // A health read reports what is active
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_HEALTH_READ;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Ack_health_data_tag, ack.which_response_data);
    TEST_ASSERT_EQUAL_HEX32(evt.fault_mask, ack.response_data.health_data.active_faults);
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_GIMBAL_ARM;

    evt.fault_mask = 0U;
    health_monitor_record(&evt);
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_ARMED, gimbal.state.gimbal_mode);
}

void test_config_save_and_config_read_response(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    opcomms_intcomm_Ack ack;

    // Save must fail while armed
    gimbal.state.gimbal_mode = opcomms_intcomm_GimbalMode_ARMED;
    cmd.packet_id = 10;
    cmd.which_cmd = opcomms_intcomm_Command_system_action_tag;
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_CONFIG_SAVE;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OPERATION_FAILED, ack.code);
    TEST_ASSERT_FALSE(mock_config_saved);

    // Save succeeds while free
    gimbal.state.gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
    gimbal.state.pan_pid_params.Kp = 6.5f;
    gimbal.state.pan_pid_params.Ki = 0.75f;
    gimbal.state.saved_configuration = false;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_TRUE(mock_config_saved);
    TEST_ASSERT_TRUE(gimbal.state.saved_configuration);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 6.5f, mock_last_saved_config.pan_pid_params.Kp);

    // Config read returns saved parameters in Ack payload
    cmd.packet_id = 11;
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_CONFIG_READ;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Ack_config_data_tag, ack.which_response_data);
    TEST_ASSERT_TRUE(ack.response_data.config_data.has_pan_pid);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 6.5f,  ack.response_data.config_data.pan_pid.kp);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.75f, ack.response_data.config_data.pan_pid.ki);
}

void test_gimbal_read_unset_and_set_responses(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.packet_id = 19;
    cmd.which_cmd = opcomms_intcomm_Command_system_action_tag;
    cmd.cmd.system_action = opcomms_intcomm_SystemAction_GIMBAL_READ;

    opcomms_intcomm_Ack ack;
    command_dispatch(&cmd, &gimbal, &ack);

    // Unset sentinels (-1) must not be scaled by 360/4096
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)GIMBAL_DEFAULT_UNSET_ROM, ack.response_data.state_data.pan_setpoint);
    TEST_ASSERT_FALSE(ack.response_data.state_data.pan_limits.is_set);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)GIMBAL_DEFAULT_UNSET_ROM, ack.response_data.state_data.pan_limits.lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)GIMBAL_DEFAULT_UNSET_ROM, ack.response_data.state_data.pan_limits.upper_limit);

    // Configured raw values must be converted to degrees
    gimbal.state.gimbal_mode = opcomms_intcomm_GimbalMode_ARMED;
    gimbal.state.pan_lower_limit = 512.0f;         // 45.0 deg
    gimbal.state.pan_upper_limit = 3584.0f;        // 315.0 deg
    gimbal.state.pan_position = 1024.0f;           // 90.0 deg
    gimbal.state.pan_position_setpoint = 2048.0f;  // 180.0 deg
    gimbal.state.streaming = true;
    gimbal.state.stream_rate = 50;

    cmd.packet_id = 20;
    command_dispatch(&cmd, &gimbal, &ack);

    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Ack_state_data_tag, ack.which_response_data);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_ARMED, ack.response_data.state_data.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  ack.response_data.state_data.pan_current_angle);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, ack.response_data.state_data.pan_setpoint);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f,  ack.response_data.state_data.pan_limits.lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 315.0f, ack.response_data.state_data.pan_limits.upper_limit);
    TEST_ASSERT_TRUE(ack.response_data.state_data.pan_limits.is_set);
    TEST_ASSERT_TRUE(ack.response_data.state_data.streaming_global);
    TEST_ASSERT_EQUAL_UINT32(50, ack.response_data.state_data.stream_rate_hz);
}

void test_setpoint_validation_boundaries_and_wraparound(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_setpoint_command_tag;
    cmd.cmd.setpoint_command.axis = opcomms_intcomm_Axis_PAN;
    opcomms_intcomm_Ack ack;

    // Unset limits must be rejected
    cmd.cmd.setpoint_command.setpoint = 90.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_UNSET_LIMITS, ack.code);

    // Standard limits: 90 deg (1024 raw) to 180 deg (2048 raw)
    gimbal.state.pan_lower_limit = 1024.0f;
    gimbal.state.pan_upper_limit = 2048.0f;

    // Out-of-range degrees and NaN
    cmd.cmd.setpoint_command.setpoint = -0.1f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    cmd.cmd.setpoint_command.setpoint = 360.1f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    cmd.cmd.setpoint_command.setpoint = NAN;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    // Valid setpoint inside limits
    cmd.cmd.setpoint_command.setpoint = 135.0f; // 1536 raw
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1536.0f, gimbal.state.pan_position_setpoint);

    // Out of soft limits
    cmd.cmd.setpoint_command.setpoint = 225.0f; // 2560 raw
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OUT_OF_LIMITS, ack.code);

    // Wrap-around limits: 315 deg (3584 raw) to 45 deg (512 raw)
    gimbal.state.pan_lower_limit = 3584.0f;
    gimbal.state.pan_upper_limit = 512.0f;

    // 360.0 deg wraps to 0.0 raw, which lies inside [3584..4095] U [0..512]
    cmd.cmd.setpoint_command.setpoint = 360.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, gimbal.state.pan_position_setpoint);

    cmd.cmd.setpoint_command.setpoint = 180.0f; // 2048 raw (forbidden)
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OUT_OF_LIMITS, ack.code);
}

void test_pid_partial_updates_validation_and_revert(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_pid_set_command_tag;
    cmd.cmd.pid_set_command.axis = opcomms_intcomm_Axis_PAN;
    cmd.cmd.pid_set_command.has_params = true;
    opcomms_intcomm_Ack ack;

    // Negative Kp must be rejected
    cmd.cmd.pid_set_command.params.has_kp = true;
    cmd.cmd.pid_set_command.params.kp = -1.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    // Inverted limits (min > max) must be rejected
    cmd.cmd.pid_set_command.params.has_kp = false;
    cmd.cmd.pid_set_command.params.has_out_lim_min = true;
    cmd.cmd.pid_set_command.params.out_lim_min = 50.0f;
    cmd.cmd.pid_set_command.params.has_out_lim_max = true;
    cmd.cmd.pid_set_command.params.out_lim_max = -50.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    // Partial update: only Kp changes, Ki/Kd/limits remain untouched
    cmd.cmd.pid_set_command.params = (opcomms_intcomm_PidParams)opcomms_intcomm_PidParams_init_zero;
    cmd.cmd.pid_set_command.params.has_kp = true;
    cmd.cmd.pid_set_command.params.kp = 8.0f;

    uint32_t prev_version = gimbal.state.params_version;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f,  gimbal.state.pan_pid_params.Kp);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.25f, gimbal.state.pan_pid_params.Ki);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.05f, gimbal.state.pan_pid_params.Kd);
    TEST_ASSERT_EQUAL_UINT32(prev_version + 1, gimbal.state.params_version);

    // Revert restores saved flash parameters and bumps params_version
    opcomms_intcomm_Command rev = opcomms_intcomm_Command_init_zero;
    rev.which_cmd = opcomms_intcomm_Command_pid_revert_command_tag;
    rev.cmd.pid_revert_command.axis = opcomms_intcomm_Axis_PAN;
    command_dispatch(&rev, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.5f, gimbal.state.pan_pid_params.Kp);
    TEST_ASSERT_EQUAL_UINT32(prev_version + 2, gimbal.state.params_version);
}

void test_unsupported_axis_rejected(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    opcomms_intcomm_Ack ack;

    cmd.which_cmd = opcomms_intcomm_Command_setpoint_command_tag;
    cmd.cmd.setpoint_command.axis = opcomms_intcomm_Axis_TILT;
    cmd.cmd.setpoint_command.setpoint = 90.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    cmd = (opcomms_intcomm_Command)opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_pid_revert_command_tag;
    cmd.cmd.pid_revert_command.axis = opcomms_intcomm_Axis_TILT;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);
}

void test_stream_command_validation_and_toggles(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_stream_command_tag;
    opcomms_intcomm_Ack ack;

    cmd.cmd.stream_command.has_stream_rate_hz = true;
    cmd.cmd.stream_command.stream_rate_hz = 0;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    cmd.cmd.stream_command.stream_rate_hz = 201;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, ack.code);

    cmd.cmd.stream_command.stream_rate_hz = 100;
    cmd.cmd.stream_command.has_global_streaming = true;
    cmd.cmd.stream_command.global_streaming = true;
    cmd.cmd.stream_command.has_pan_axis_stream = true;
    cmd.cmd.stream_command.pan_axis_stream = true;
    cmd.cmd.stream_command.has_pan_pid_stream = true;
    cmd.cmd.stream_command.pan_pid_stream = true;
    command_dispatch(&cmd, &gimbal, &ack);

    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL_UINT16(100, gimbal.state.stream_rate);
    TEST_ASSERT_TRUE(gimbal.state.pan_axis_stream);
    TEST_ASSERT_TRUE(gimbal.state.pan_pid_stream);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_arm_and_free_lifecycle);
    RUN_TEST(test_arm_rejected_while_a_fault_is_active);
    RUN_TEST(test_config_save_and_config_read_response);
    RUN_TEST(test_gimbal_read_unset_and_set_responses);
    RUN_TEST(test_setpoint_validation_boundaries_and_wraparound);
    RUN_TEST(test_pid_partial_updates_validation_and_revert);
    RUN_TEST(test_unsupported_axis_rejected);
    RUN_TEST(test_stream_command_validation_and_toggles);
    return UNITY_END();
}

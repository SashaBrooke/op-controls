#include <math.h>
#include "unity.h"
#include "health/health_monitor.h"
#include "comms/command.h"
#include "hardware_configuration.h"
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
    motion_params_t default_motion = {
        .max_vel = 4096.0f, .max_accel = 8192.0f, .homing_vel = 512.0f, .homing_accel = 1024.0f,
    };
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        gimbal.config.pid_params[i] = default_params;
        gimbal.state.axes[i].pid_params = default_params;
        gimbal.config.motion_params[i] = default_motion;
        gimbal.state.axes[i].motion_params = default_motion;
    }
    gimbal.engine.pan_position_controller = pid_setup(default_params, 4096.0f);
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 0.0f;

#if TILT_AXIS_PRESENT
    // Tilt homed as continuous, so tests about pan are not blocked by it
    gimbal.state.axes[opcomms_intcomm_Axis_TILT].lower_limit = GIMBAL_360_ROM;
    gimbal.state.axes[opcomms_intcomm_Axis_TILT].upper_limit = GIMBAL_360_ROM;
#endif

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
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 1000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 2000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 2500.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OUT_OF_LIMITS, ack.code);

    // Arming inside limits succeeds and locks setpoint to current raw position
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 1450.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_ARMED, gimbal.state.gimbal_mode);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1450.0f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].position_setpoint);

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

    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 1000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 2000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 1500.0f;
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
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kp = 6.5f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Ki = 0.75f;
    gimbal.state.saved_configuration = false;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_TRUE(mock_config_saved);
    TEST_ASSERT_TRUE(gimbal.state.saved_configuration);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 6.5f, mock_last_saved_config.pid_params[opcomms_intcomm_Axis_PAN].Kp);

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
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 512.0f;         // 45.0 deg
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 3584.0f;        // 315.0 deg
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 1024.0f;           // 90.0 deg
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position_setpoint = 2048.0f;  // 180.0 deg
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
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 1024.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 2048.0f;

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
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1536.0f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].position_setpoint);

    // Out of soft limits
    cmd.cmd.setpoint_command.setpoint = 225.0f; // 2560 raw
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OUT_OF_LIMITS, ack.code);

    // Wrap-around limits: 315 deg (3584 raw) to 45 deg (512 raw)
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 3584.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 512.0f;

    // 360.0 deg wraps to 0.0 raw, which lies inside [3584..4095] U [0..512]
    cmd.cmd.setpoint_command.setpoint = 360.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].position_setpoint);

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
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f,  gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kp);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.25f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Ki);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.05f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kd);
    TEST_ASSERT_EQUAL_UINT32(prev_version + 1, gimbal.state.params_version);

    // Revert restores saved flash parameters and bumps params_version
    opcomms_intcomm_Command rev = opcomms_intcomm_Command_init_zero;
    rev.which_cmd = opcomms_intcomm_Command_pid_revert_command_tag;
    rev.cmd.pid_revert_command.axis = opcomms_intcomm_Axis_PAN;
    command_dispatch(&rev, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.5f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kp);
    TEST_ASSERT_EQUAL_UINT32(prev_version + 2, gimbal.state.params_version);
}

#if !TILT_AXIS_PRESENT
void test_absent_tilt_rejected(void) {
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
#endif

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

static opcomms_intcomm_Ack dispatch_action(opcomms_intcomm_SystemAction action) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_system_action_tag;
    cmd.cmd.system_action = action;
    opcomms_intcomm_Ack ack;
    command_dispatch(&cmd, &gimbal, &ack);
    return ack;
}

void test_home_starts_a_run_from_free(void) {
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 1000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 2000.0f;

    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_HOME);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, gimbal.state.gimbal_mode);
    TEST_ASSERT_EQUAL_UINT32(1, gimbal.state.homing_seq);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit);

    // Arming would abort the run
    ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_HOMING_ACTIVE, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, gimbal.state.gimbal_mode);

    // Homing again mid-run is refused, not restarted; FREE aborts it
    ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_HOME);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_HOMING_ACTIVE, ack.code);
    TEST_ASSERT_EQUAL_UINT32(1, gimbal.state.homing_seq);

    ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_FREE);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, gimbal.state.gimbal_mode);
}

void test_home_rejected_while_armed_or_faulted(void) {
    gimbal.state.gimbal_mode = opcomms_intcomm_GimbalMode_ARMED;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 1000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 2000.0f;
    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_HOME);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OPERATION_FAILED, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_ARMED, gimbal.state.gimbal_mode);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit);

    gimbal.state.gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
    fault_event_t evt = {
        .source     = FAULT_SOURCE_ENCODER,
        .fault_mask = fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL),
    };
    health_monitor_record(&evt);
    ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_HOME);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_FAULTS_ACTIVE, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, gimbal.state.gimbal_mode);
}

void test_resting_on_a_limit_switch_blocks_homing_and_arming(void) {
    // The limit module raises this while FREE whenever a switch is pressed,
    // including the lower one: no run starts on a switch
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 1000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 2000.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 1500.0f;
    fault_event_t on_switch = {
        .source     = FAULT_SOURCE_CONTROL,
        .axis       = opcomms_intcomm_Axis_PAN,
        .fault_mask = fault_bit_mask(opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT),
    };
    health_monitor_record(&on_switch);

    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_FAULTS_ACTIVE,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_HOME).code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_FAULTS_ACTIVE,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM).code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_FREE, gimbal.state.gimbal_mode);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit);  // Limits kept

    // Moved off the switch: both allowed again
    on_switch.fault_mask = 0U;
    health_monitor_record(&on_switch);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_HOME).code);
}

void test_gimbal_read_reports_homing_results(void) {
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].homing_phase = opcomms_intcomm_HomingPhase_DONE;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_hw_limit = 0.0f;       // 0 deg
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_hw_limit = 2048.0f;    // 180 deg
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 512.0f;        // 45 deg
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 1536.0f;       // 135 deg

    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_READ);
    const opcomms_intcomm_GimbalStateData *st = &ack.response_data.state_data;
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_DONE, st->pan_homing_phase);
    TEST_ASSERT_TRUE(st->pan_limits.is_set);
    TEST_ASSERT_FALSE(st->pan_limits.continuous);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f,   st->pan_limits.hw_lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, st->pan_limits.hw_upper_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f,  st->pan_limits.lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 135.0f, st->pan_limits.upper_limit);

    // Continuous: the marker is passed through, not scaled
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_hw_limit = GIMBAL_360_ROM;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_hw_limit = GIMBAL_360_ROM;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = GIMBAL_360_ROM;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = GIMBAL_360_ROM;
    ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_READ);
    st = &ack.response_data.state_data;
    TEST_ASSERT_TRUE(st->pan_limits.is_set);
    TEST_ASSERT_TRUE(st->pan_limits.continuous);
    TEST_ASSERT_EQUAL_FLOAT((float)GIMBAL_360_ROM, st->pan_limits.lower_limit);
    TEST_ASSERT_EQUAL_FLOAT((float)GIMBAL_360_ROM, st->pan_limits.hw_upper_limit);
}

void test_arm_allowed_with_continuous_limits(void) {
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = GIMBAL_360_ROM;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = GIMBAL_360_ROM;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].position = 3000.0f;

    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_ARMED, gimbal.state.gimbal_mode);
}

void test_status_stream_toggle(void) {
    TEST_ASSERT_TRUE(gimbal.state.status_stream);

    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_stream_command_tag;
    cmd.cmd.stream_command.has_status_stream = true;
    cmd.cmd.stream_command.status_stream = false;
    opcomms_intcomm_Ack ack;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FALSE(gimbal.state.status_stream);
}

void test_gimbal_read_reports_tilt(void) {
    gimbal_axis_state_t *tilt = &gimbal.state.axes[opcomms_intcomm_Axis_TILT];
    tilt->homing_phase = opcomms_intcomm_HomingPhase_FAILED;
    tilt->lower_limit = 1024.0f;     // 90 deg
    tilt->upper_limit = 2048.0f;     // 180 deg
    tilt->lower_hw_limit = 512.0f;   // 45 deg
    tilt->position = 1536.0f;        // 135 deg
    tilt->position_setpoint = 1024.0f;

    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_READ);
    const opcomms_intcomm_GimbalStateData *st = &ack.response_data.state_data;
#if TILT_AXIS_PRESENT
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, st->tilt_homing_phase);
    TEST_ASSERT_TRUE(st->has_tilt_limits);
    TEST_ASSERT_TRUE(st->tilt_limits.is_set);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  st->tilt_limits.lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, st->tilt_limits.upper_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f,  st->tilt_limits.hw_lower_limit);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 135.0f, st->tilt_current_angle);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  st->tilt_setpoint);
#else
    // Not fitted: nothing reported
    TEST_ASSERT_FALSE(st->has_tilt_limits);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_IDLE, st->tilt_homing_phase);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, st->tilt_current_angle);
#endif
    TEST_ASSERT_FALSE(st->pan_limits.is_set);
}

void test_arm_needs_every_present_axis_homed_and_in_limits(void) {
    gimbal_axis_state_t *pan  = &gimbal.state.axes[opcomms_intcomm_Axis_PAN];
    gimbal_axis_state_t *tilt = &gimbal.state.axes[opcomms_intcomm_Axis_TILT];
    pan->lower_limit = 1000.0f;
    pan->upper_limit = 2000.0f;
    pan->position = 1500.0f;

#if TILT_AXIS_PRESENT
    tilt->lower_limit = GIMBAL_DEFAULT_UNSET_ROM;
    tilt->upper_limit = GIMBAL_DEFAULT_UNSET_ROM;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_UNSET_LIMITS,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM).code);

    tilt->lower_limit = 100.0f;
    tilt->upper_limit = 200.0f;
    tilt->position = 300.0f;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OUT_OF_LIMITS,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM).code);

    tilt->position = 150.0f;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM).code);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, tilt->position_setpoint);
#else
    // Tilt not fitted: pan alone is enough, and tilt is left alone
    tilt->position = 300.0f;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK,
                      dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_ARM).code);
    TEST_ASSERT_EQUAL_FLOAT(GIMBAL_DEFAULT_UNSET_ROM, tilt->position_setpoint);
#endif
    TEST_ASSERT_EQUAL_FLOAT(1500.0f, pan->position_setpoint);
}

#if TILT_AXIS_PRESENT
void test_tilt_setpoint_and_pid_commands(void) {
    gimbal_axis_state_t *tilt = &gimbal.state.axes[opcomms_intcomm_Axis_TILT];
    tilt->lower_limit = 1024.0f;
    tilt->upper_limit = 2048.0f;

    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    opcomms_intcomm_Ack ack;
    cmd.which_cmd = opcomms_intcomm_Command_setpoint_command_tag;
    cmd.cmd.setpoint_command.axis = opcomms_intcomm_Axis_TILT;
    cmd.cmd.setpoint_command.setpoint = 135.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1536.0f, tilt->position_setpoint);

    cmd = (opcomms_intcomm_Command)opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_pid_set_command_tag;
    cmd.cmd.pid_set_command.axis = opcomms_intcomm_Axis_TILT;
    cmd.cmd.pid_set_command.has_params = true;
    cmd.cmd.pid_set_command.params.has_kp = true;
    cmd.cmd.pid_set_command.params.kp = 3.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, tilt->pid_params.Kp);
    TEST_ASSERT_EQUAL_FLOAT(1.5f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kp);

    // Saved per axis, and read back per axis
    command_dispatch(&(opcomms_intcomm_Command){
        .which_cmd = opcomms_intcomm_Command_system_action_tag,
        .cmd.system_action = opcomms_intcomm_SystemAction_CONFIG_SAVE }, &gimbal, &ack);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, mock_last_saved_config.pid_params[opcomms_intcomm_Axis_TILT].Kp);
    ack = dispatch_action(opcomms_intcomm_SystemAction_CONFIG_READ);
    TEST_ASSERT_TRUE(ack.response_data.config_data.has_tilt_pid);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, ack.response_data.config_data.tilt_pid.kp);

    cmd = (opcomms_intcomm_Command)opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_pid_revert_command_tag;
    cmd.cmd.pid_revert_command.axis = opcomms_intcomm_Axis_TILT;
    tilt->pid_params.Kp = 9.0f;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, tilt->pid_params.Kp);
}
#endif

static opcomms_intcomm_Ack dispatch(opcomms_intcomm_Command cmd) {
    opcomms_intcomm_Ack ack;
    command_dispatch(&cmd, &gimbal, &ack);
    return ack;
}

void test_setpoint_with_velocity_is_a_new_target(void) {
    gimbal_axis_state_t *pan = &gimbal.state.axes[opcomms_intcomm_Axis_PAN];
    pan->lower_limit = 0.0f;
    pan->upper_limit = 4000.0f;
    uint32_t seq = pan->setpoint_seq;

    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_setpoint_command_tag;
    cmd.cmd.setpoint_command.axis = opcomms_intcomm_Axis_PAN;
    cmd.cmd.setpoint_command.setpoint = 90.0f;
    cmd.cmd.setpoint_command.has_velocity = true;
    cmd.cmd.setpoint_command.velocity = -45.0f;   // deg/s
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, dispatch(cmd).code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1024.0f, pan->position_setpoint);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -512.0f, pan->setpoint_velocity);
    TEST_ASSERT_EQUAL_UINT32(seq + 1, pan->setpoint_seq);

    // Same position again is still a new target (timed afresh); no velocity means still
    cmd.cmd.setpoint_command.has_velocity = false;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, dispatch(cmd).code);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pan->setpoint_velocity);
    TEST_ASSERT_EQUAL_UINT32(seq + 2, pan->setpoint_seq);

    cmd.cmd.setpoint_command.has_velocity = true;
    cmd.cmd.setpoint_command.velocity = INFINITY;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, dispatch(cmd).code);
    TEST_ASSERT_EQUAL_UINT32(seq + 2, pan->setpoint_seq);
}

void test_kv_is_set_with_the_pid_params(void) {
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_pid_set_command_tag;
    cmd.cmd.pid_set_command.axis = opcomms_intcomm_Axis_PAN;
    cmd.cmd.pid_set_command.has_params = true;
    cmd.cmd.pid_set_command.params.has_kv = true;
    cmd.cmd.pid_set_command.params.kv = 0.02f;
    uint32_t version = gimbal.state.params_version;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, dispatch(cmd).code);
    TEST_ASSERT_EQUAL_FLOAT(0.02f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kv);
    TEST_ASSERT_EQUAL_UINT32(version + 1, gimbal.state.params_version);

    cmd.cmd.pid_set_command.params.kv = -1.0f;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, dispatch(cmd).code);
}

void test_pid_values_must_be_real_numbers(void) {
    pid_params_t before = gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params;
    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_pid_set_command_tag;
    cmd.cmd.pid_set_command.axis = opcomms_intcomm_Axis_PAN;
    cmd.cmd.pid_set_command.has_params = true;

    cmd.cmd.pid_set_command.params.has_kp = true;
    cmd.cmd.pid_set_command.params.kp = NAN;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, dispatch(cmd).code);

    cmd.cmd.pid_set_command.params.kp = 1.0f;
    cmd.cmd.pid_set_command.params.has_out_lim_max = true;
    cmd.cmd.pid_set_command.params.out_lim_max = INFINITY;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, dispatch(cmd).code);

    // Nothing changed by either
    TEST_ASSERT_EQUAL_MEMORY(&before, &gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params,
                             sizeof(before));
}

void test_motion_params_set_save_read_and_revert(void) {
    motion_params_t *active = &gimbal.state.axes[opcomms_intcomm_Axis_PAN].motion_params;

    opcomms_intcomm_Command cmd = opcomms_intcomm_Command_init_zero;
    cmd.which_cmd = opcomms_intcomm_Command_motion_set_command_tag;
    cmd.cmd.motion_set_command.axis = opcomms_intcomm_Axis_PAN;
    cmd.cmd.motion_set_command.has_params = true;
    cmd.cmd.motion_set_command.params.has_max_vel = true;
    cmd.cmd.motion_set_command.params.max_vel = 90.0f;        // deg/s
    cmd.cmd.motion_set_command.params.has_homing_vel = true;
    cmd.cmd.motion_set_command.params.homing_vel = 22.5f;
    gimbal.state.saved_configuration = true;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, dispatch(cmd).code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1024.0f, active->max_vel);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 256.0f, active->homing_vel);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8192.0f, active->max_accel);  // Not given: unchanged
    TEST_ASSERT_FALSE(gimbal.state.saved_configuration);

    // Zero, negative or non-finite limits are refused, and nothing changes
    cmd.cmd.motion_set_command.params.max_vel = 0.0f;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, dispatch(cmd).code);
    cmd.cmd.motion_set_command.params.max_vel = NAN;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_INVALID_DATA, dispatch(cmd).code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1024.0f, active->max_vel);

    // Saved, then read back in degrees with Kv
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK,
                      dispatch_action(opcomms_intcomm_SystemAction_CONFIG_SAVE).code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1024.0f,
                             mock_last_saved_config.motion_params[opcomms_intcomm_Axis_PAN].max_vel);
    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_CONFIG_READ);
    const opcomms_intcomm_GimbalConfigData *cfg = &ack.response_data.config_data;
    TEST_ASSERT_TRUE(cfg->has_pan_motion);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  cfg->pan_motion.max_vel);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 720.0f, cfg->pan_motion.max_accel);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 22.5f,  cfg->pan_motion.homing_vel);
    TEST_ASSERT_TRUE(cfg->pan_pid.has_kv);
#if TILT_AXIS_PRESENT
    TEST_ASSERT_TRUE(cfg->has_tilt_motion);
#else
    TEST_ASSERT_FALSE(cfg->has_tilt_motion);
#endif

    // Revert to saved
    active->max_vel = 1.0f;
    opcomms_intcomm_Command rev = opcomms_intcomm_Command_init_zero;
    rev.which_cmd = opcomms_intcomm_Command_motion_revert_command_tag;
    rev.cmd.motion_revert_command.axis = opcomms_intcomm_Axis_PAN;
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, dispatch(rev).code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1024.0f, active->max_vel);
}

void test_active_config_read_shows_unsaved_changes(void) {
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kp = 9.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].pid_params.Kv = 0.03f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].motion_params.max_vel = 1024.0f;  // 90 deg/s

    opcomms_intcomm_Ack active = dispatch_action(opcomms_intcomm_SystemAction_CONFIG_READ_ACTIVE);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, active.code);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Ack_config_data_tag, active.which_response_data);
    TEST_ASSERT_EQUAL_FLOAT(9.0f,  active.response_data.config_data.pan_pid.kp);
    TEST_ASSERT_EQUAL_FLOAT(0.03f, active.response_data.config_data.pan_pid.kv);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, active.response_data.config_data.pan_motion.max_vel);

    // The saved config is unchanged until CONFIG_SAVE
    opcomms_intcomm_Ack saved = dispatch_action(opcomms_intcomm_SystemAction_CONFIG_READ);
    TEST_ASSERT_EQUAL_FLOAT(1.5f, saved.response_data.config_data.pan_pid.kp);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 360.0f, saved.response_data.config_data.pan_motion.max_vel);
}

void test_gimbal_read_reports_stream_flags(void) {
    gimbal.state.pan_axis_stream  = false;
    gimbal.state.pan_pid_stream   = true;
    gimbal.state.tilt_axis_stream = true;
    gimbal.state.tilt_pid_stream  = false;
    gimbal.state.status_stream    = false;

    opcomms_intcomm_Ack ack = dispatch_action(opcomms_intcomm_SystemAction_GIMBAL_READ);
    const opcomms_intcomm_GimbalStateData *st = &ack.response_data.state_data;
    TEST_ASSERT_TRUE(st->has_stream_flags);
    TEST_ASSERT_FALSE(st->stream_flags.pan_axis_stream);
    TEST_ASSERT_TRUE(st->stream_flags.pan_pid_stream);
    TEST_ASSERT_TRUE(st->stream_flags.tilt_axis_stream);
    TEST_ASSERT_FALSE(st->stream_flags.tilt_pid_stream);
    TEST_ASSERT_FALSE(st->stream_flags.status_stream);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_arm_and_free_lifecycle);
    RUN_TEST(test_arm_rejected_while_a_fault_is_active);
    RUN_TEST(test_config_save_and_config_read_response);
    RUN_TEST(test_gimbal_read_unset_and_set_responses);
    RUN_TEST(test_setpoint_validation_boundaries_and_wraparound);
    RUN_TEST(test_pid_partial_updates_validation_and_revert);
#if !TILT_AXIS_PRESENT
    RUN_TEST(test_absent_tilt_rejected);
#endif
    RUN_TEST(test_stream_command_validation_and_toggles);
    RUN_TEST(test_home_starts_a_run_from_free);
    RUN_TEST(test_home_rejected_while_armed_or_faulted);
    RUN_TEST(test_resting_on_a_limit_switch_blocks_homing_and_arming);
    RUN_TEST(test_gimbal_read_reports_homing_results);
    RUN_TEST(test_arm_allowed_with_continuous_limits);
    RUN_TEST(test_status_stream_toggle);
    RUN_TEST(test_gimbal_read_reports_tilt);
    RUN_TEST(test_arm_needs_every_present_axis_homed_and_in_limits);
    RUN_TEST(test_setpoint_with_velocity_is_a_new_target);
    RUN_TEST(test_kv_is_set_with_the_pid_params);
    RUN_TEST(test_pid_values_must_be_real_numbers);
    RUN_TEST(test_motion_params_set_save_read_and_revert);
    RUN_TEST(test_active_config_read_shows_unsaved_changes);
    RUN_TEST(test_gimbal_read_reports_stream_flags);
#if TILT_AXIS_PRESENT
    RUN_TEST(test_tilt_setpoint_and_pid_commands);
#endif
    return UNITY_END();
}

#include "comms/command.h"
#include "health/health_monitor.h"
#include "sensors/as5600.h"
#include "gimbal/gimbal_configuration.h"
#include "software_configuration.h"
#include "utils/rotary_utils.h"

/* Apply stream rate and channel enable toggles */
static void handle_stream_cmd(const opcomms_intcomm_StreamCommand *sc,
                              gimbal_t *gimbal,
                              opcomms_intcomm_Ack *ack) {
    if (sc->has_stream_rate_hz) {
        if (sc->stream_rate_hz < GIMBAL_MIN_STREAM_RATE_HZ ||
            sc->stream_rate_hz > GIMBAL_MAX_STREAM_RATE_HZ) {
            ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
            return;
        }
        gimbal->state.stream_rate = (uint16_t)sc->stream_rate_hz;
    }
    if (sc->has_global_streaming) gimbal->state.streaming        = sc->global_streaming;
    if (sc->has_pan_axis_stream)  gimbal->state.pan_axis_stream  = sc->pan_axis_stream;
    if (sc->has_pan_pid_stream)   gimbal->state.pan_pid_stream   = sc->pan_pid_stream;
}

/* Execute gimbal mode transitions, flash persistence, and state/config reads */
static void handle_system_action(opcomms_intcomm_SystemAction action,
                                 gimbal_t *gimbal,
                                 opcomms_intcomm_Ack *ack) {
    switch (action) {
        case opcomms_intcomm_SystemAction_GIMBAL_FREE:
            gimbal->state.gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
            break;

        case opcomms_intcomm_SystemAction_GIMBAL_ARM: {
            if (health_monitor_get_active_faults() != 0U) {
                ack->code = opcomms_intcomm_AckCode_FAULTS_ACTIVE;
                return;
            }
            if (gimbal->state.pan_lower_limit == GIMBAL_DEFAULT_UNSET_ROM ||
                gimbal->state.pan_upper_limit == GIMBAL_DEFAULT_UNSET_ROM) {
                ack->code = opcomms_intcomm_AckCode_UNSET_LIMITS;
                return;
            }
            float current_angle = gimbal->state.pan_position;
            if (in_rotary_limits(current_angle,
                                 gimbal->state.pan_lower_limit,
                                 gimbal->state.pan_upper_limit) != ROTARYUTILS_SUCCESS) {
                ack->code = opcomms_intcomm_AckCode_OUT_OF_LIMITS;
                break;
            }
            // Hold current position upon arming
            gimbal->state.pan_position_setpoint = current_angle;
            gimbal->state.gimbal_mode = opcomms_intcomm_GimbalMode_ARMED;
            ack->code = opcomms_intcomm_AckCode_OK;
            break;
        }

        case opcomms_intcomm_SystemAction_CONFIG_SAVE:
            // Only allow flash writes when motors are disabled
            if (gimbal->state.gimbal_mode != opcomms_intcomm_GimbalMode_FREE) {
                ack->code = opcomms_intcomm_AckCode_OPERATION_FAILED;
                return;
            }
            gimbal->config.pan_pid_params = gimbal->state.pan_pid_params;
            save_gimbal_configuration(&gimbal->config);
            gimbal->state.saved_configuration = true;
            break;

        case opcomms_intcomm_SystemAction_CONFIG_READ: {
            ack->which_response_data = opcomms_intcomm_Ack_config_data_tag;
            opcomms_intcomm_GimbalConfigData *cfg = &ack->response_data.config_data;
            const pid_params_t *saved = &gimbal->config.pan_pid_params;

            cfg->has_pan_pid = true;
            cfg->pan_pid.has_kp          = true; cfg->pan_pid.kp          = saved->Kp;
            cfg->pan_pid.has_ki          = true; cfg->pan_pid.ki          = saved->Ki;
            cfg->pan_pid.has_kd          = true; cfg->pan_pid.kd          = saved->Kd;
            cfg->pan_pid.has_tau         = true; cfg->pan_pid.tau         = saved->tau;
            cfg->pan_pid.has_out_lim_min = true; cfg->pan_pid.out_lim_min = saved->outLimMin;
            cfg->pan_pid.has_out_lim_max = true; cfg->pan_pid.out_lim_max = saved->outLimMax;
            cfg->pan_pid.has_int_lim_min = true; cfg->pan_pid.int_lim_min = saved->intLimMin;
            cfg->pan_pid.has_int_lim_max = true; cfg->pan_pid.int_lim_max = saved->intLimMax;
            break;
        }

        case opcomms_intcomm_SystemAction_GIMBAL_READ: {
            ack->which_response_data = opcomms_intcomm_Ack_state_data_tag;
            opcomms_intcomm_GimbalStateData *st = &ack->response_data.state_data;

            bool limits_set = (gimbal->state.pan_lower_limit != GIMBAL_DEFAULT_UNSET_ROM &&
                               gimbal->state.pan_upper_limit != GIMBAL_DEFAULT_UNSET_ROM);

            // Convert internal raw encoder angles to degrees for external Protobuf response
            st->mode = gimbal->state.gimbal_mode;
            st->saved_configuration = gimbal->state.saved_configuration;
            st->pan_setpoint = (gimbal->state.pan_position_setpoint == GIMBAL_DEFAULT_UNSET_ROM)
                ? (float)GIMBAL_DEFAULT_UNSET_ROM
                : as5600_raw_to_degrees(gimbal->state.pan_position_setpoint);
            st->pan_current_angle = as5600_raw_to_degrees(gimbal->state.pan_position);
            st->has_pan_limits = true;
            st->pan_limits.is_set = limits_set;
            st->pan_limits.lower_limit = limits_set
                ? as5600_raw_to_degrees(gimbal->state.pan_lower_limit)
                : (float)GIMBAL_DEFAULT_UNSET_ROM;
            st->pan_limits.upper_limit = limits_set
                ? as5600_raw_to_degrees(gimbal->state.pan_upper_limit)
                : (float)GIMBAL_DEFAULT_UNSET_ROM;
            st->streaming_global = gimbal->state.streaming;
            st->stream_rate_hz   = gimbal->state.stream_rate;
            break;
        }

        case opcomms_intcomm_SystemAction_HEALTH_READ: {
            ack->which_response_data = opcomms_intcomm_Ack_health_data_tag;
            opcomms_intcomm_HealthStateData *health = &ack->response_data.health_data;
            health->active_warnings = health_monitor_get_active_warnings();
            health->active_faults   = health_monitor_get_active_faults();
            break;
        }

        default:
            ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
            break;
    }
}

/* Validate incoming degree setpoint, convert to raw units, and check soft limits */
static void handle_setpoint_cmd(const opcomms_intcomm_SetpointCommand *sp,
                                gimbal_t *gimbal,
                                opcomms_intcomm_Ack *ack) {
    if (sp->axis != opcomms_intcomm_Axis_PAN ||
        !(sp->setpoint >= MIN_DEGREES && sp->setpoint <= MAX_DEGREES)) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    if (gimbal->state.pan_lower_limit == GIMBAL_DEFAULT_UNSET_ROM ||
        gimbal->state.pan_upper_limit == GIMBAL_DEFAULT_UNSET_ROM) {
        ack->code = opcomms_intcomm_AckCode_UNSET_LIMITS;
        return;
    }

    // Convert degrees to raw encoder counts (wrap 360.0 deg -> 0.0 raw)
    float setpoint_raw = as5600_degrees_to_raw(sp->setpoint);
    if (setpoint_raw >= (float)AS5600_ANGULAR_RESOLUTION) {
        setpoint_raw = 0.0f;
    }

    if (in_rotary_limits(setpoint_raw,
                         gimbal->state.pan_lower_limit,
                         gimbal->state.pan_upper_limit) != ROTARYUTILS_SUCCESS) {
        ack->code = opcomms_intcomm_AckCode_OUT_OF_LIMITS;
        return;
    }

    gimbal->state.pan_position_setpoint = setpoint_raw;
}

/* Validate and apply new PID gains/limits to active runtime state */
static void handle_pid_set_cmd(const opcomms_intcomm_PidSetCommand *pc,
                               gimbal_t *gimbal,
                               opcomms_intcomm_Ack *ack) {
    if (pc->axis != opcomms_intcomm_Axis_PAN || !pc->has_params) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    const opcomms_intcomm_PidParams *p = &pc->params;
    pid_params_t *active = &gimbal->state.pan_pid_params;

    if ((p->has_kp && p->kp < 0.0f) || (p->has_ki && p->ki < 0.0f) ||
        (p->has_kd && p->kd < 0.0f) || (p->has_tau && p->tau < 0.0f)) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    float nextOutMin = p->has_out_lim_min ? p->out_lim_min : active->outLimMin;
    float nextOutMax = p->has_out_lim_max ? p->out_lim_max : active->outLimMax;
    float nextIntMin = p->has_int_lim_min ? p->int_lim_min : active->intLimMin;
    float nextIntMax = p->has_int_lim_max ? p->int_lim_max : active->intLimMax;

    if (nextOutMin > nextOutMax || nextIntMin > nextIntMax) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    if (p->has_kp)          active->Kp        = p->kp;
    if (p->has_ki)          active->Ki        = p->ki;
    if (p->has_kd)          active->Kd        = p->kd;
    if (p->has_tau)         active->tau       = p->tau;
    if (p->has_out_lim_min) active->outLimMin = p->out_lim_min;
    if (p->has_out_lim_max) active->outLimMax = p->out_lim_max;
    if (p->has_int_lim_min) active->intLimMin = p->int_lim_min;
    if (p->has_int_lim_max) active->intLimMax = p->int_lim_max;

    // Bump version so control_task applies updated parameters
    gimbal->state.params_version++;
    gimbal->state.saved_configuration = false;
}

/* Revert active PID parameters back to the saved flash configuration */
static void handle_pid_revert_cmd(const opcomms_intcomm_PidRevertCommand *rev,
                                  gimbal_t *gimbal,
                                  opcomms_intcomm_Ack *ack) {
    if (rev->axis != opcomms_intcomm_Axis_PAN) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }
    gimbal->state.pan_pid_params = gimbal->config.pan_pid_params;
    gimbal->state.params_version++;
}

/* Dispatch a decoded Protobuf command and populate its Ack response */
void command_dispatch(const opcomms_intcomm_Command *cmd,
                      gimbal_t *gimbal,
                      opcomms_intcomm_Ack *ack_out) {
    *ack_out = (opcomms_intcomm_Ack)opcomms_intcomm_Ack_init_zero;
    ack_out->packet_id = cmd->packet_id;
    ack_out->code      = opcomms_intcomm_AckCode_OK;

    switch (cmd->which_cmd) {
        case opcomms_intcomm_Command_stream_command_tag:
            handle_stream_cmd(&cmd->cmd.stream_command, gimbal, ack_out);
            break;
        case opcomms_intcomm_Command_system_action_tag:
            handle_system_action(cmd->cmd.system_action, gimbal, ack_out);
            break;
        case opcomms_intcomm_Command_setpoint_command_tag:
            handle_setpoint_cmd(&cmd->cmd.setpoint_command, gimbal, ack_out);
            break;
        case opcomms_intcomm_Command_pid_set_command_tag:
            handle_pid_set_cmd(&cmd->cmd.pid_set_command, gimbal, ack_out);
            break;
        case opcomms_intcomm_Command_pid_revert_command_tag:
            handle_pid_revert_cmd(&cmd->cmd.pid_revert_command, gimbal, ack_out);
            break;
        default:
            ack_out->code = opcomms_intcomm_AckCode_INVALID_DATA;
            break;
    }
}

#include <math.h>

#include "comms/command.h"
#include "comms/proto_codec.h"
#include "health/health_monitor.h"
#include "sensors/axis_encoder.h"
#include "gimbal/gimbal_configuration.h"
#include "gimbal/gimbal_homing.h"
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
    if (sc->has_tilt_axis_stream) gimbal->state.tilt_axis_stream = sc->tilt_axis_stream;
    if (sc->has_tilt_pid_stream)  gimbal->state.tilt_pid_stream  = sc->tilt_pid_stream;
    if (sc->has_status_stream)    gimbal->state.status_stream    = sc->status_stream;
}

/* Soft and hardware limits of one axis, in degrees */
static void fill_axis_limits(opcomms_intcomm_Axis axis, const gimbal_axis_state_t *ax,
                             opcomms_intcomm_AxisLimits *out) {
    bool set = (ax->lower_limit != GIMBAL_DEFAULT_UNSET_ROM &&
                ax->upper_limit != GIMBAL_DEFAULT_UNSET_ROM);

    out->is_set         = set;
    out->continuous     = (ax->lower_limit == GIMBAL_360_ROM && ax->upper_limit == GIMBAL_360_ROM);
    out->lower_limit    = set ? axis_angle_to_degrees(axis, ax->lower_limit)    : (float)GIMBAL_DEFAULT_UNSET_ROM;
    out->upper_limit    = set ? axis_angle_to_degrees(axis, ax->upper_limit)    : (float)GIMBAL_DEFAULT_UNSET_ROM;
    out->hw_lower_limit = set ? axis_angle_to_degrees(axis, ax->lower_hw_limit) : (float)GIMBAL_DEFAULT_UNSET_ROM;
    out->hw_upper_limit = set ? axis_angle_to_degrees(axis, ax->upper_hw_limit) : (float)GIMBAL_DEFAULT_UNSET_ROM;
}

static void fill_pid_params(const pid_params_t *p, opcomms_intcomm_PidParams *out) {
    out->has_kp          = true; out->kp          = p->Kp;
    out->has_ki          = true; out->ki          = p->Ki;
    out->has_kd          = true; out->kd          = p->Kd;
    out->has_tau         = true; out->tau         = p->tau;
    out->has_out_lim_min = true; out->out_lim_min = p->outLimMin;
    out->has_out_lim_max = true; out->out_lim_max = p->outLimMax;
    out->has_int_lim_min = true; out->int_lim_min = p->intLimMin;
    out->has_int_lim_max = true; out->int_lim_max = p->intLimMax;
    out->has_kv          = true; out->kv          = p->Kv;
}

static void fill_motion_params(opcomms_intcomm_Axis axis, const motion_params_t *m,
                               opcomms_intcomm_MotionParams *out) {
    out->has_max_vel      = true; out->max_vel      = axis_raw_to_degrees(axis, m->max_vel);
    out->has_max_accel    = true; out->max_accel    = axis_raw_to_degrees(axis, m->max_accel);
    out->has_homing_vel   = true; out->homing_vel   = axis_raw_to_degrees(axis, m->homing_vel);
    out->has_homing_accel = true; out->homing_accel = axis_raw_to_degrees(axis, m->homing_accel);
}

/* `true` if every present axis is within its soft limits */
static bool present_axes_in_limits(const gimbal_state_t *state) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        const gimbal_axis_state_t *ax = &state->axes[i];
        if (gimbal_axis_present((opcomms_intcomm_Axis)i) &&
            in_rotary_limits(ax->position, ax->lower_limit, ax->upper_limit) != ROTARYUTILS_SUCCESS) {
            return false;
        }
    }
    return true;
}

/* PID and motion params for every present axis, in protocol units */
static void fill_config_data(const pid_params_t pid[_opcomms_intcomm_Axis_ARRAYSIZE],
                             const motion_params_t motion[_opcomms_intcomm_Axis_ARRAYSIZE],
                             opcomms_intcomm_Ack *ack) {
    ack->which_response_data = opcomms_intcomm_Ack_config_data_tag;
    opcomms_intcomm_GimbalConfigData *cfg = &ack->response_data.config_data;

    cfg->has_pan_pid = true;
    fill_pid_params(&pid[opcomms_intcomm_Axis_PAN], &cfg->pan_pid);
    cfg->has_pan_motion = true;
    fill_motion_params(opcomms_intcomm_Axis_PAN, &motion[opcomms_intcomm_Axis_PAN], &cfg->pan_motion);

    if (gimbal_axis_present(opcomms_intcomm_Axis_TILT)) {
        cfg->has_tilt_pid = true;
        fill_pid_params(&pid[opcomms_intcomm_Axis_TILT], &cfg->tilt_pid);
        cfg->has_tilt_motion = true;
        fill_motion_params(opcomms_intcomm_Axis_TILT, &motion[opcomms_intcomm_Axis_TILT], &cfg->tilt_motion);
    }
}

/* Execute gimbal mode transitions, flash persistence, and state/config reads */
static void handle_system_action(opcomms_intcomm_SystemAction action,
                                 gimbal_t *gimbal,
                                 opcomms_intcomm_Ack *ack) {
    switch (action) {
        case opcomms_intcomm_SystemAction_GIMBAL_FREE:
            gimbal->state.gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
            break;

        case opcomms_intcomm_SystemAction_GIMBAL_HOME:
            // Homes every present axis at once
            if (gimbal->state.gimbal_mode == opcomms_intcomm_GimbalMode_HOMING) {
                ack->code = opcomms_intcomm_AckCode_HOMING_ACTIVE;
                return;
            }
            if (health_monitor_get_active_faults() != 0U) {
                ack->code = opcomms_intcomm_AckCode_FAULTS_ACTIVE;
                return;
            }
            // Only from FREE: never take over from an armed gimbal mid-move
            if (gimbal_homing_start(&gimbal->state) != GIMBAL_HOMING_STARTED) {
                ack->code = opcomms_intcomm_AckCode_OPERATION_FAILED;
                return;
            }
            break;

        case opcomms_intcomm_SystemAction_GIMBAL_ARM: {
            // Arming would abort the run, and the old limits are already cleared
            if (gimbal->state.gimbal_mode == opcomms_intcomm_GimbalMode_HOMING) {
                ack->code = opcomms_intcomm_AckCode_HOMING_ACTIVE;
                return;
            }
            if (health_monitor_get_active_faults() != 0U) {
                ack->code = opcomms_intcomm_AckCode_FAULTS_ACTIVE;
                return;
            }
            if (!gimbal_state_limits_set(&gimbal->state)) {
                ack->code = opcomms_intcomm_AckCode_UNSET_LIMITS;
                return;
            }
            if (!present_axes_in_limits(&gimbal->state)) {
                ack->code = opcomms_intcomm_AckCode_OUT_OF_LIMITS;
                break;
            }
            // Hold current position upon arming
            for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                gimbal_axis_state_t *ax = &gimbal->state.axes[i];
                if (gimbal_axis_present((opcomms_intcomm_Axis)i)) {
                    gimbal_axis_set_setpoint(ax, ax->position, 0.0f);
                }
            }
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
            for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                gimbal->config.pid_params[i]    = gimbal->state.axes[i].pid_params;
                gimbal->config.motion_params[i] = gimbal->state.axes[i].motion_params;
            }
            save_gimbal_configuration(&gimbal->config);
            gimbal->state.saved_configuration = true;
            break;

        case opcomms_intcomm_SystemAction_CONFIG_READ: {
            // Saved in flash
            pid_params_t pid[_opcomms_intcomm_Axis_ARRAYSIZE];
            motion_params_t motion[_opcomms_intcomm_Axis_ARRAYSIZE];
            for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                pid[i]    = gimbal->config.pid_params[i];
                motion[i] = gimbal->config.motion_params[i];
            }
            fill_config_data(pid, motion, ack);
            break;
        }

        case opcomms_intcomm_SystemAction_CONFIG_READ_ACTIVE: {
            // In use now, including changes not yet saved
            pid_params_t pid[_opcomms_intcomm_Axis_ARRAYSIZE];
            motion_params_t motion[_opcomms_intcomm_Axis_ARRAYSIZE];
            for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                pid[i]    = gimbal->state.axes[i].pid_params;
                motion[i] = gimbal->state.axes[i].motion_params;
            }
            fill_config_data(pid, motion, ack);
            break;
        }

        case opcomms_intcomm_SystemAction_GIMBAL_READ: {
            ack->which_response_data = opcomms_intcomm_Ack_state_data_tag;
            opcomms_intcomm_GimbalStateData *st = &ack->response_data.state_data;

            // Raw encoder angles are converted to degrees for the protocol
            const gimbal_axis_state_t *pan  = &gimbal->state.axes[opcomms_intcomm_Axis_PAN];
            const gimbal_axis_state_t *tilt = &gimbal->state.axes[opcomms_intcomm_Axis_TILT];
            st->mode = gimbal->state.gimbal_mode;
            st->saved_configuration = gimbal->state.saved_configuration;

            st->pan_setpoint      = axis_angle_to_degrees(opcomms_intcomm_Axis_PAN, pan->position_setpoint);
            st->pan_current_angle = axis_angle_to_degrees(opcomms_intcomm_Axis_PAN, pan->position);
            st->has_pan_limits    = true;
            fill_axis_limits(opcomms_intcomm_Axis_PAN, pan, &st->pan_limits);
            st->pan_homing_phase  = pan->homing_phase;

            if (gimbal_axis_present(opcomms_intcomm_Axis_TILT)) {
                st->tilt_setpoint      = axis_angle_to_degrees(opcomms_intcomm_Axis_TILT, tilt->position_setpoint);
                st->tilt_current_angle = axis_angle_to_degrees(opcomms_intcomm_Axis_TILT, tilt->position);
                st->has_tilt_limits    = true;
                fill_axis_limits(opcomms_intcomm_Axis_TILT, tilt, &st->tilt_limits);
                st->tilt_homing_phase  = tilt->homing_phase;
            }
            st->has_stream_flags = true;
            st->stream_flags = (opcomms_intcomm_StreamFlags){
                .pan_axis_stream  = gimbal->state.pan_axis_stream,
                .pan_pid_stream   = gimbal->state.pan_pid_stream,
                .tilt_axis_stream = gimbal->state.tilt_axis_stream,
                .tilt_pid_stream  = gimbal->state.tilt_pid_stream,
                .status_stream    = gimbal->state.status_stream,
            };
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
    if (!gimbal_axis_present(sp->axis) ||
        !(sp->setpoint >= MIN_DEGREES && sp->setpoint <= MAX_DEGREES) ||
        (sp->has_velocity && !isfinite(sp->velocity))) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    gimbal_axis_state_t *ax = &gimbal->state.axes[sp->axis];
    if (ax->lower_limit == GIMBAL_DEFAULT_UNSET_ROM ||
        ax->upper_limit == GIMBAL_DEFAULT_UNSET_ROM) {
        ack->code = opcomms_intcomm_AckCode_UNSET_LIMITS;
        return;
    }

    // Convert degrees to raw encoder counts (wrap 360.0 deg -> 0.0 raw)
    float setpoint_raw = axis_degrees_to_raw(sp->axis, sp->setpoint);
    if (setpoint_raw >= axis_counts_per_turn(sp->axis)) {
        setpoint_raw = 0.0f;
    }

    if (in_rotary_limits(setpoint_raw, ax->lower_limit, ax->upper_limit) != ROTARYUTILS_SUCCESS) {
        ack->code = opcomms_intcomm_AckCode_OUT_OF_LIMITS;
        return;
    }

    // The planner limits how fast this is followed (max_vel), and stops it at the soft limits
    float velocity_raw = sp->has_velocity ? axis_degrees_to_raw(sp->axis, sp->velocity) : 0.0f;
    gimbal_axis_set_setpoint(ax, setpoint_raw, velocity_raw);
}

/* `true` if absent, or a finite number */
static bool finite_if_given(bool has, float value) {
    return !has || isfinite(value);
}

/* Validate and apply new PID gains/limits to active runtime state */
static void handle_pid_set_cmd(const opcomms_intcomm_PidSetCommand *pc,
                               gimbal_t *gimbal,
                               opcomms_intcomm_Ack *ack) {
    if (!gimbal_axis_present(pc->axis) || !pc->has_params) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    const opcomms_intcomm_PidParams *p = &pc->params;
    pid_params_t *active = &gimbal->state.axes[pc->axis].pid_params;

    // Every value given must be a real number, as for setpoints and motion params
    if (!finite_if_given(p->has_kp, p->kp) || !finite_if_given(p->has_ki, p->ki) ||
        !finite_if_given(p->has_kd, p->kd) || !finite_if_given(p->has_tau, p->tau) ||
        !finite_if_given(p->has_kv, p->kv) ||
        !finite_if_given(p->has_out_lim_min, p->out_lim_min) ||
        !finite_if_given(p->has_out_lim_max, p->out_lim_max) ||
        !finite_if_given(p->has_int_lim_min, p->int_lim_min) ||
        !finite_if_given(p->has_int_lim_max, p->int_lim_max)) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    if ((p->has_kp && p->kp < 0.0f) || (p->has_ki && p->ki < 0.0f) ||
        (p->has_kd && p->kd < 0.0f) || (p->has_tau && p->tau < 0.0f) ||
        (p->has_kv && !(p->kv >= 0.0f))) {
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
    if (p->has_kv)          active->Kv        = p->kv;

    // Bump version so control_task applies updated parameters
    gimbal->state.params_version++;
    gimbal->state.saved_configuration = false;
}

/* Revert active PID parameters back to the saved flash configuration */
static void handle_pid_revert_cmd(const opcomms_intcomm_PidRevertCommand *rev,
                                  gimbal_t *gimbal,
                                  opcomms_intcomm_Ack *ack) {
    if (!gimbal_axis_present(rev->axis)) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }
    gimbal->state.axes[rev->axis].pid_params = gimbal->config.pid_params[rev->axis];
    gimbal->state.params_version++;
}

/* `true` if absent, or a finite value above zero */
static bool valid_limit(bool has, float value) {
    return !has || (isfinite(value) && value > 0.0f);
}

/* Validate and apply new motion limits (degrees) to the active runtime state */
static void handle_motion_set_cmd(const opcomms_intcomm_MotionSetCommand *mc,
                                  gimbal_t *gimbal,
                                  opcomms_intcomm_Ack *ack) {
    const opcomms_intcomm_MotionParams *m = &mc->params;
    if (!gimbal_axis_present(mc->axis) || !mc->has_params ||
        !valid_limit(m->has_max_vel, m->max_vel) ||
        !valid_limit(m->has_max_accel, m->max_accel) ||
        !valid_limit(m->has_homing_vel, m->homing_vel) ||
        !valid_limit(m->has_homing_accel, m->homing_accel)) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }

    // Read by the control task every cycle; homing takes its values at the start of a run
    motion_params_t *active = &gimbal->state.axes[mc->axis].motion_params;
    if (m->has_max_vel)      active->max_vel      = axis_degrees_to_raw(mc->axis, m->max_vel);
    if (m->has_max_accel)    active->max_accel    = axis_degrees_to_raw(mc->axis, m->max_accel);
    if (m->has_homing_vel)   active->homing_vel   = axis_degrees_to_raw(mc->axis, m->homing_vel);
    if (m->has_homing_accel) active->homing_accel = axis_degrees_to_raw(mc->axis, m->homing_accel);
    gimbal->state.saved_configuration = false;
}

/* Revert active motion limits back to the saved flash configuration */
static void handle_motion_revert_cmd(const opcomms_intcomm_MotionRevertCommand *rev,
                                     gimbal_t *gimbal,
                                     opcomms_intcomm_Ack *ack) {
    if (!gimbal_axis_present(rev->axis)) {
        ack->code = opcomms_intcomm_AckCode_INVALID_DATA;
        return;
    }
    gimbal->state.axes[rev->axis].motion_params = gimbal->config.motion_params[rev->axis];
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
        case opcomms_intcomm_Command_motion_set_command_tag:
            handle_motion_set_cmd(&cmd->cmd.motion_set_command, gimbal, ack_out);
            break;
        case opcomms_intcomm_Command_motion_revert_command_tag:
            handle_motion_revert_cmd(&cmd->cmd.motion_revert_command, gimbal, ack_out);
            break;
        default:
            ack_out->code = opcomms_intcomm_AckCode_INVALID_DATA;
            break;
    }
}

/* Encode an Ack into a COBS-framed wire packet ready for txQueue */
bool command_encode_ack(const opcomms_intcomm_Ack *ack, wire_frame_t *out_wire) {
    opcomms_intcomm_IntcommPacket pkt = opcomms_intcomm_IntcommPacket_init_zero;
    pkt.which_payload = opcomms_intcomm_IntcommPacket_ack_tag;
    pkt.payload.ack   = *ack;
    return proto_encode_packet(&pkt, out_wire);
}

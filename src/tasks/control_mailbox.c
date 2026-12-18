#include "FreeRTOS.h"
#include "queue.h"

#include "tasks/control_mailbox.h"

void control_mailbox_build(const gimbal_state_t *state, control_input_t *in) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        const gimbal_axis_state_t *ax = &state->axes[i];
        axis_control_input_t *axis_in = &in->axes[i];

        *axis_in = (axis_control_input_t){
            .mode            = gimbal_axis_present((opcomms_intcomm_Axis)i)
                                   ? state->gimbal_mode : opcomms_intcomm_GimbalMode_FREE,
            .setpoint_raw    = ax->position_setpoint,
            .setpoint_vel_raw = ax->setpoint_velocity,
            .setpoint_seq    = ax->setpoint_seq,
            .lower_limit_raw = ax->lower_limit,
            .upper_limit_raw = ax->upper_limit,
            .pid_params      = ax->pid_params,
            .motion_params   = ax->motion_params,
            .params_version  = state->params_version,
            .homing_seq      = state->homing_seq,
        };
    }
}

void control_mailbox_publish(task_context_t *ctx) {
    control_input_t ctrl_in = {0};
    xQueuePeek(ctx->controlCmdQueue, &ctrl_in, 0);
    control_mailbox_build(&ctx->gimbal->state, &ctrl_in);
    xQueueOverwrite(ctx->controlCmdQueue, &ctrl_in);
}

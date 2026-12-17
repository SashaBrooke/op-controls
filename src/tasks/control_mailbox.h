/**
 * @file control_mailbox.h
 * @brief Publishes the gimbal state to the control task's command mailbox.
 */

#ifndef CONTROL_MAILBOX_H
#define CONTROL_MAILBOX_H

#include "task_context.h"

/**
 * @brief Fills the control input from the gimbal state. Axes that are not
 *        present stay FREE. Motion params are kept from `in`.
 */
void control_mailbox_build(const gimbal_state_t *state, control_input_t *in);

/**
 * @brief Overwrites the control mailbox from the gimbal state.
 *        Caller must hold gimbalMutex.
 */
void control_mailbox_publish(task_context_t *ctx);

#endif // CONTROL_MAILBOX_H

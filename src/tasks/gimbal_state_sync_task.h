#ifndef GIMBAL_STATE_SYNC_TASK_H
#define GIMBAL_STATE_SYNC_TASK_H

/**
 * @brief Applies homing events from the control task to the gimbal state
 *        (including returning to FREE when a run ends), and streams a status
 *        frame when the mode or a homing phase changes.
 *
 * The control task only queues events (never locks), so the gimbal mutex is
 * taken here, on Core 0.
 */
void gimbal_state_sync_task(void *pvParameters);

#endif // GIMBAL_STATE_SYNC_TASK_H

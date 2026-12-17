/**
 * @file task_context.h
 * @brief Shared task context structures.
 */

#ifndef TASK_CONTEXT_H
#define TASK_CONTEXT_H

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"

#include "gimbal/gimbal.h"
#include "controls/control_types.h"
#include "health/health_types.h"

/**
 * @struct task_context_t
 * @brief Shared handles and state pointer passed to FreeRTOS tasks.
 */
typedef struct {
    gimbal_t         *gimbal;              /**< Pointer to the global gimbal instance */
    SemaphoreHandle_t gimbalMutex;         /**< Mutex protecting gimbal state */
    QueueHandle_t     rxQueue;             /**< Incoming messages */
    QueueHandle_t     txQueue;             /**< Outgoing messages */
    QueueHandle_t     controlCmdQueue;     /**< Length-1 overwrite mailbox */
    QueueHandle_t     controlOutputQueue;  /**< Length-1 overwrite mailbox */
    QueueHandle_t     faultQueue;          /**< Queue for system/module fault events */
    QueueHandle_t     homingEventQueue;    /**< Homing phase changes from the control task */
} task_context_t;

#endif // TASK_CONTEXT_H

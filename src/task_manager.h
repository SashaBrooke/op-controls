/**
 * @file task_manager.h
 * @brief Centralised task creation and management
 */

#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include "gimbal/gimbal.h"
#include "task_context.h"

// Core affinity masks
#define CORE_0_MASK  (1 << 0)
#define CORE_1_MASK  (1 << 1)

// Task priorities (higher number = higher priority)
#define PRIORITY_SYNC            7
#define PRIORITY_CONTROLS        6
#define PRIORITY_COMMS_SERVICE   5
#define PRIORITY_COMMS_RX        4
#define PRIORITY_COMMS_TX        3
#define PRIORITY_HEALTH_MANAGER  6  // Above all comms, so faults disarm promptly
#define PRIORITY_COMMS_PROCESS   2
#define PRIORITY_STATE_SYNC      3  // Above command processing, so homing results land promptly
#define PRIORITY_STREAM          1

// Task stack sizes
#define STACK_SIZE_SYNC            256
#define STACK_SIZE_CONTROLS        1024
#define STACK_SIZE_COMMS_SERVICE   1024
#define STACK_SIZE_COMMS_RX        1024
#define STACK_SIZE_COMMS_PROCESS   1536
#define STACK_SIZE_STREAM          1024
#define STACK_SIZE_COMMS_TX        1024
#define STACK_SIZE_HEALTH_MANAGER  1024
#define STACK_SIZE_STATE_SYNC      1024

// Queue lengths
#define RX_QUEUE_LEN     8
#define TX_QUEUE_LEN     16
#define FAULT_QUEUE_LEN  32
#define HOMING_EVENT_QUEUE_LEN  16 // At most 7 phase changes per axis in a run

void task_manager_init(gimbal_t *gimbal);

#endif // TASK_MANAGER_H

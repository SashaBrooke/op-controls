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
#include "tasks/health_manager_task.h"

/**
 * @struct control_input_t
 * @brief Snapshot of control targets and parameters.
 */
typedef struct {
    gimbal_mode_e mode;           /**< Current operational mode */

    float setpoint_raw;           /**< Target pan position in raw encoder units */

    float lower_limit_raw;        /**< Lower soft limit in raw encoder units */
    float upper_limit_raw;        /**< Upper soft limit in raw encoder units */

    pid_params_t pan_pid_params;  /**< Active pan PID gains and clamp limits */
    uint32_t params_version;      /**< Monotonic counter incremented when PID params change */
} control_input_t;

/**
 * @struct control_output_t
 * @brief Snapshot of sensor, motor, and PID loop outputs.
 */
typedef struct {
    float pan_position_raw;  /**< Measured pan angle in raw encoder units */
    float pan_setpoint_raw;  /**< Active pan setpoint in raw encoder units */

    uint16_t pan_motor_pwm;  /**< Applied motor PWM duty cycle (0-100) */
    uint8_t pan_motor_dir;   /**< Applied motor direction pin state */

    float pan_p_term;        /**< Current PID proportional term */
    float pan_i_term;        /**< Current PID integral term */
    float pan_d_term;        /**< Current PID derivative term */
    float pan_pid_output;    /**< Current clamped PID controller output */

    bool limit_fault;    /**< True if a hardware limit switch has been tripped */
} control_output_t;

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
} task_context_t;

#endif // TASK_CONTEXT_H

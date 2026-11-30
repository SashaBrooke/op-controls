#ifndef HEALTH_MANAGER_TASK_H
#define HEALTH_MANAGER_TASK_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Subsystem that originated the fault.
 */
typedef enum {
    FAULT_SOURCE_NONE = 0,
    FAULT_SOURCE_CONTROL,
    FAULT_SOURCE_ENCODER,
    FAULT_SOURCE_COMMS,
    FAULT_SOURCE_SYSTEM,
} fault_source_e;

/**
 * @brief Specific, granular fault codes for diagnostics.
 */
typedef enum {
    FAULT_CODE_NONE = 0,

    // Hard limit switch faults (100 - 199)
    FAULT_CODE_PAN_LOWER_LIMIT_TRIPPED  = 100,
    FAULT_CODE_PAN_UPPER_LIMIT_TRIPPED  = 101,
    FAULT_CODE_TILT_LOWER_LIMIT_TRIPPED = 102,
    FAULT_CODE_TILT_UPPER_LIMIT_TRIPPED = 103,

    // Encoder faults (200 - 299)
    // FAULT_CODE_PAN_ENCODER_I2C_ERR      = 200,
    // FAULT_CODE_PAN_ENCODER_MAGNET_WEAK  = 201,
    // FAULT_CODE_PAN_ENCODER_MAGNET_HIGH  = 202,
    // FAULT_CODE_TILT_ENCODER_I2C_ERR     = 210,

    // Control / Motion faults (300 - 399)
    // FAULT_CODE_HOMING_TIMEOUT           = 300,
    // FAULT_CODE_HOMING_INSUFFICIENT_ROM  = 301,
    // FAULT_CODE_CONTROL_LOOP_OVERRUN     = 302,
} fault_code_e;

/**
 * @brief Severity level determining host alert priority and recovery policy.
 */
typedef enum {
    FAULT_SEVERITY_WARNING = 0, // Informational / recoverable without disarming
    FAULT_SEVERITY_ERROR,       // Operational fault; disarms axis/gimbal
    FAULT_SEVERITY_CRITICAL,    // Hardware safety stop; requires manual inspection/re-arm
} fault_severity_e;

/**
 * @brief Self-contained fault snapshot captured at the exact moment of detection.
 */
typedef struct {
    uint64_t timestamp_us;      /**< Timestamp (time_us_64()) when fault was detected */
    fault_source_e source;      /**< Originating subsystem */
    fault_code_e code;          /**< Specific fault identifier */
    fault_severity_e severity;  /**< Severity classification */
    bool requires_disarm;       /**< True if health_manager must transition gimbal to FREE */

    // Contextual diagnostic snapshot at the moment of the fault
    float measured_raw;         /**< Measured encoder position (or primary metric) at fault */
    float setpoint_raw;         /**< Active setpoint (or secondary metric) at fault */
    int32_t detail_code;        /**< Optional low-level error code (e.g. I2C status, GPIO mask) */
} fault_event_t;

void health_manager_task(void *pvParameters);

#endif // HEALTH_MANAGER_TASK_H

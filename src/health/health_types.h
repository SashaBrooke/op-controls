/**
 * @file health_types.h
 * @brief Fault bitmasks, severity helpers, and health event definitions.
 */

#ifndef HEALTH_TYPES_H
#define HEALTH_TYPES_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    FAULT_SOURCE_NONE = 0,
    FAULT_SOURCE_CONTROL,
    FAULT_SOURCE_ENCODER,
    FAULT_SOURCE_COMMS,
    FAULT_SOURCE_SYSTEM,
} fault_source_e;

typedef enum {
    FAULT_SEVERITY_WARNING = 0,
    FAULT_SEVERITY_FAULT,
} fault_severity_e;

/* Warning bits (bits 0..15): non-disarming conditions */
typedef enum {
    WARNING_BIT_PAN_MAG_LOW        = (1 << 0),
    WARNING_BIT_PAN_MAG_HIGH       = (1 << 1),
    WARNING_BIT_TILT_MAG_LOW       = (1 << 2),
    WARNING_BIT_TILT_MAG_HIGH      = (1 << 3),
    WARNING_BIT_ENCODER_READ_RETRY = (1 << 4),
} warning_bit_e;

/* Fault bits (bits 16..30): disarming safety faults */
typedef enum {
    FAULT_BIT_PAN_LOWER_LIMIT      = (1 << 16),
    FAULT_BIT_PAN_UPPER_LIMIT      = (1 << 17),
    FAULT_BIT_TILT_LOWER_LIMIT     = (1 << 18),
    FAULT_BIT_TILT_UPPER_LIMIT     = (1 << 19),
    FAULT_BIT_PAN_ENCODER_FAIL     = (1 << 20),
    FAULT_BIT_TILT_ENCODER_FAIL    = (1 << 21),
} fault_bit_e;

#define WARNING_MASK_ALL ((uint32_t)( \
    WARNING_BIT_PAN_MAG_LOW | \
    WARNING_BIT_PAN_MAG_HIGH | \
    WARNING_BIT_TILT_MAG_LOW | \
    WARNING_BIT_TILT_MAG_HIGH | \
    WARNING_BIT_ENCODER_READ_RETRY))

#define FAULT_MASK_ALL ((uint32_t)( \
    FAULT_BIT_PAN_LOWER_LIMIT | \
    FAULT_BIT_PAN_UPPER_LIMIT | \
    FAULT_BIT_TILT_LOWER_LIMIT | \
    FAULT_BIT_TILT_UPPER_LIMIT | \
    FAULT_BIT_PAN_ENCODER_FAIL | \
    FAULT_BIT_TILT_ENCODER_FAIL))

static inline bool fault_mask_has_faults(uint32_t mask) {
    return (mask & FAULT_MASK_ALL) != 0U;
}

static inline fault_severity_e fault_severity_from_mask(uint32_t mask) {
    return fault_mask_has_faults(mask) ? FAULT_SEVERITY_FAULT : FAULT_SEVERITY_WARNING;
}

typedef struct {
    uint64_t         timestamp_us;
    fault_source_e   source;
    uint32_t         active_mask;     /**< Bitmask of active warning/fault bits (0 = all cleared) */
    fault_severity_e severity;        /**< FAULT_SEVERITY_FAULT if any FAULT_BIT_* is active */
    bool             requires_disarm; /**< True when severity == FAULT_SEVERITY_FAULT */
} fault_event_t;

#endif // HEALTH_TYPES_H

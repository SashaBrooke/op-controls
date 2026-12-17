/**
 * @file health_types.h
 * @brief Warning/fault bitmask helpers and health event definitions.
 *
 * The WarningBit and FaultBit enums (intcomm.proto) are bit positions within
 * two separate 32-bit masks. Any bit set in a fault mask requires a disarm.
 */

#ifndef HEALTH_TYPES_H
#define HEALTH_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#include "intcomm.pb.h"

_Static_assert(_opcomms_intcomm_WarningBit_ARRAYSIZE <= 32, "WarningBit exceeds 32-bit mask");
_Static_assert(_opcomms_intcomm_FaultBit_ARRAYSIZE <= 32, "FaultBit exceeds 32-bit mask");

typedef enum {
    FAULT_SOURCE_NONE = 0,
    FAULT_SOURCE_CONTROL,
    FAULT_SOURCE_ENCODER,
    FAULT_SOURCE_COMMS,
    FAULT_SOURCE_RTOS_CONTROL, /**< Control loop, reported by the motor watchdog */
    FAULT_SOURCE_RTOS_HEALTH,  /**< Health manager, reported by the control task */
    FAULT_SOURCE_BOOT,         /**< Raised once at startup */
    FAULT_SOURCE_HOMING,       /**< Homing failed warnings */
    FAULT_SOURCE_COUNT,
} fault_source_e;

static inline uint32_t warning_bit_mask(opcomms_intcomm_WarningBit bit) {
    return UINT32_C(1) << (uint32_t)bit;
}

static inline uint32_t fault_bit_mask(opcomms_intcomm_FaultBit bit) {
    return UINT32_C(1) << (uint32_t)bit;
}

static inline bool warning_is_active(uint32_t warning_mask, opcomms_intcomm_WarningBit bit) {
    return (warning_mask & warning_bit_mask(bit)) != 0U;
}

static inline bool fault_is_active(uint32_t fault_mask, opcomms_intcomm_FaultBit bit) {
    return (fault_mask & fault_bit_mask(bit)) != 0U;
}

typedef struct {
    uint64_t       timestamp_us;
    fault_source_e source;
    opcomms_intcomm_Axis axis;
    uint32_t       warning_mask; /**< Active WarningBit positions (0 = none) */
    uint32_t       fault_mask;   /**< Active FaultBit positions (0 = none) */
    uint32_t       raised_warning_mask; /**< Raised since the last queued event */
    uint32_t       raised_fault_mask;   /**< Raised since the last queued event */
} fault_event_t;

#endif // HEALTH_TYPES_H

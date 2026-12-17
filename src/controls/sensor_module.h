#ifndef SENSOR_MODULE_H
#define SENSOR_MODULE_H

#include <stdint.h>
#include <stdbool.h>

#include "gimbal/gimbal.h"
#include "controls/control_types.h"
#include "health/health_types.h"

typedef struct {
    float         raw_angle;
    bool          healthy;
    bool          mask_changed;
    uint32_t      fault_mask;
    fault_event_t fault;
} sensor_reading_t;

void sensor_module_init(void);


/**
 * @brief Call once a step's fault event has been queued. Until then, each step
 *        keeps reporting `mask_changed` so the event is offered again.
 */
void sensor_module_fault_sent(opcomms_intcomm_Axis axis, const fault_event_t *evt);

sensor_reading_t sensor_module_step(
    opcomms_intcomm_Axis axis,
    gimbal_t *gimbal,
    uint64_t now_us
);

#endif // SENSOR_MODULE_H

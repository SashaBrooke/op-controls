#include "gimbal_engine.h"
#include "gimbal_configuration.h"
#include "hardware_configuration.h"
#include "software_configuration.h"
#include "controls/pid.h"
#include "sensors/as5600.h"
#include "utils/time_utils.h"

/* Set up gimbal PID controllers and hardware sensors */
void setup_gimbal_engine(gimbal_engine_t *engine, gimbal_configuration_t *config) {
    // Initialize PID controller from saved/default configuration parameters
    engine->pan_position_controller = pid_setup(
        config->pid_params[opcomms_intcomm_Axis_PAN],
        (float)AS5600_ANGULAR_RESOLUTION
    );

    // Setup pan encoder
    engine->pan_encoder = as5600_setup(PAN_I2C_PORT, PAN_ENC_DIR_PIN, AS5600_CLOCK_WISE);

#if TILT_AXIS_PRESENT
    engine->tilt_encoder = as5600_setup(TILT_I2C_PORT, TILT_ENC_DIR_PIN, AS5600_CLOCK_WISE);
#endif
}

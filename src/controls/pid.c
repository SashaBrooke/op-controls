/**
 * @file pid.c
 * @brief Source file for PID controller implementation.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "controls/pid.h"
#include "utils/rotary_utils.h"
#include "gimbal/gimbal_state.h"

#define NO_OUTPUT 0.0f

/* Setup the PID controller */
pid_controller_t pid_setup(pid_params_t params, float maxMeasurement) {

    // Prevent invalid configurations
    if (maxMeasurement <= 0.0f) {
        // TODO: queue error packet
        exit(EXIT_FAILURE);
    }

    // Initialize the PID structure
    pid_controller_t pid = {
        .params = params,
        .proportional = 0.0f,
        .integrator = 0.0f,
        .differentiator = 0.0f,
        .prevError = 0.0f,
        .prevMeasurement = 0.0f,
        .hasPrevMeasurement = false,
        .output = 0.0f,
        .maxMeasurement = maxMeasurement
    };

    return pid;
}

/* Update tunable PID parameters without resetting runtime state */
void pid_apply_params(volatile pid_controller_t *pid, const pid_params_t *params) {
    if (pid == NULL || params == NULL) {
        return;
    }

    pid->params.Kp        = params->Kp;
    pid->params.Ki        = params->Ki;
    pid->params.Kd        = params->Kd;
    pid->params.tau       = params->tau;
    pid->params.outLimMin = params->outLimMin;
    pid->params.outLimMax = params->outLimMax;
    pid->params.intLimMin = params->intLimMin;
    pid->params.intLimMax = params->intLimMax;
    pid->params.Kv        = params->Kv;

    // Re-clamp existing integrator to new bounds
    if (pid->integrator > pid->params.intLimMax) {
        pid->integrator = pid->params.intLimMax;
    } else if (pid->integrator < pid->params.intLimMin) {
        pid->integrator = pid->params.intLimMin;
    }
}

/* Reset PID saved state parameters */
void pid_reset(volatile pid_controller_t *pid) {
    if (pid == NULL) {
        return;
    }

    pid->proportional = 0.0f;
    pid->integrator = 0.0f;
    pid->differentiator = 0.0f;
    pid->prevError = 0.0f;
    pid->prevMeasurement = 0.0f;
    pid->hasPrevMeasurement = false;
    pid->output = 0.0f;
}

/* Update the PID controller */
float pid_update(volatile pid_controller_t *pid, float setpoint, float measurement,
                 float lowerLimit, float upperLimit, float dt) {
    if (pid == NULL) {
        return NO_OUTPUT;
    }
    if (dt <= 0.0f) {
        pid->output = NO_OUTPUT;
        return pid->output;
    }

    // Error signal
    float error;
    rotaryutils_result_e result;

    if (lowerLimit == GIMBAL_DEFAULT_UNSET_ROM || upperLimit == GIMBAL_DEFAULT_UNSET_ROM) {
        result = calculate_rotary_error(&error, measurement, setpoint, pid->maxMeasurement);
    } else if (lowerLimit == GIMBAL_360_ROM && upperLimit == GIMBAL_360_ROM) {
        result = calculate_rotary_error(&error, measurement, setpoint, pid->maxMeasurement);
    } else {
        if (in_rotary_limits(measurement, lowerLimit, upperLimit) == ROTARYUTILS_UNALLOWED_REGION) {
            // Get nearest limit
            float toLower, toUpper;
            calculate_rotary_error(&toLower, measurement, lowerLimit, pid->maxMeasurement);
            calculate_rotary_error(&toUpper, measurement, upperLimit, pid->maxMeasurement);

            // Return max output towards nearest limit
            float closest = fminf(fabsf(toLower), fabsf(toUpper));

            // NOTE: Potential divide by zero below if measurement is exactly at a
            // limit, but this should never happen because it would be considered in
            // limits rather than in the unallowed region.
            float dirToClosestLimit = fabsf(toLower) == closest ? toLower / closest : toUpper / closest;

            pid->output = pid->params.outLimMax * dirToClosestLimit; // Can lower this to reduce instability near limits
            return pid->output;
        }

        result = calculate_rotary_error__limits(&error, measurement, setpoint, pid->maxMeasurement,
            lowerLimit, upperLimit);
    }

    if (result != ROTARYUTILS_SUCCESS) {
        pid->output = NO_OUTPUT;
        return pid->output;
    }

    const volatile pid_params_t *params = &pid->params;

    // Proportional term
    pid->proportional = params->Kp * error;

    // Integral term with anti-windup clamping
    pid->integrator += 0.5f * params->Ki * dt * (error + pid->prevError);

    if (pid->integrator > params->intLimMax) {
        pid->integrator = params->intLimMax;
    } else if (pid->integrator < params->intLimMin) {
        pid->integrator = params->intLimMin;
    }

    // Measurement change, the short way round (no kick when crossing the encoder's zero)
    float measurementDelta = 0.0f;
    if (pid->hasPrevMeasurement) {
        calculate_rotary_error(&measurementDelta, pid->prevMeasurement, measurement,
                               pid->maxMeasurement);
    }

    // Derivative term (band-limited differentiator)
    pid->differentiator = (-2.0f * params->Kd * measurementDelta
                        + (2.0f * params->tau - dt) * pid->differentiator)
                        / (2.0f * params->tau + dt);

    // Compute output
    pid->output = pid->proportional + pid->integrator + pid->differentiator;

    // Clamp output
    if (pid->output > params->outLimMax) {
        pid->output = params->outLimMax;
    } else if (pid->output < params->outLimMin) {
        pid->output = params->outLimMin;
    }

    // Save state for next update
    pid->prevError = error;
    pid->prevMeasurement = measurement;
    pid->hasPrevMeasurement = true;

    return pid->output;
}

/* Normalise controller output to specified range */
float pid_normalise_output(volatile pid_controller_t *pid, float newMin, float newMax) {
    if (pid == NULL || newMin >= newMax) {
        return NO_OUTPUT;
    }

    return ((pid->output - pid->params.outLimMin) / 
        (pid->params.outLimMax - pid->params.outLimMin) * 
        (newMax - newMin) + newMin);
}

/* Add velocity feedforward and clamp to the output limits */
float pid_add_feedforward(const volatile pid_controller_t *pid, float output, float velocity) {
    if (pid == NULL) {
        return NO_OUTPUT;
    }

    float total = output + pid->params.Kv * velocity;
    if (total > pid->params.outLimMax) {
        total = pid->params.outLimMax;
    } else if (total < pid->params.outLimMin) {
        total = pid->params.outLimMin;
    }
    return total;
}

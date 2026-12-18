/**
 * @file pid.h
 * @brief A simple PID controller implementation.
 *
 * This implementation uses the classic PID algorithm to implement a simple
 * controller with the added benefits of using derivative low pass filtering 
 * and integral term clamping. The module also contains associated functions 
 * for configuring and updating the PID controller.
 * 
 * @note This implementation has a special use case for rotational control,
 *       able to determine the 'shortest' path to a desired setpoint by
 *       wrapping around the provided maximum measurement to zero.
 * 
 * Modified from 'PID' by Philip Salmony (see LICENSE-PID): 
 * @link https://github.com/pms67/PID
 */

#ifndef PID_H
#define PID_H

#include <stdbool.h>

/**
 * @struct pid_params_t
 * @brief Tunable gains and clamp limits for a PID controller.
 */
typedef struct {
    float Kp;               /**< Proportional gain */
    float Ki;               /**< Integral gain */
    float Kd;               /**< Derivative gain */

    float tau;              /**< Low pass filter coefficient for derivative term */

    float outLimMin;        /**< Minimum output limit */
    float outLimMax;        /**< Maximum output limit */

    float intLimMin;        /**< Minimum integrator limit */
    float intLimMax;        /**< Maximum integrator limit */

    float Kv;               /**< Velocity feedforward gain (see pid_add_feedforward) */
} pid_params_t;

/**
 * @struct pid_controller_t
 * @brief Structure representing a PID controller.
 *
 * This structure stores all parameters and internal states for a 
 * Proportional-Integral-Derivative (PID) controller.
 */
typedef struct {
    pid_params_t params;    /**< Tunable PID gains and limits */

    float proportional;     /**< Current proportional value */
    float integrator;       /**< Current integrator value */
    float differentiator;   /**< Current differentiator value */

    float prevError;        /**< Previous error value */
    float prevMeasurement;  /**< Previous measurement value */
    bool  hasPrevMeasurement; /**< `false` after setup/reset: no derivative kick on the first update */

    float output;           /**< Current output value */

    float maxMeasurement;   /**< Maximum measurement value (for rotational angular wrapping) */
} pid_controller_t;

/**
 * @brief Initializes a PID controller with specified parameters.
 *
 * @param params Tunable PID gains and clamping limits.
 * @param maxMeasurement Maximum measurement value (for rotational angular wrapping).
 * @return A `pid_controller_t` structure initialized with the specified parameters.
 */
pid_controller_t pid_setup(pid_params_t params, float maxMeasurement);

/**
 * @brief Updates tunable PID parameters without resetting runtime state.
 *
 * @param pid Pointer to the PID controller structure.
 * @param params Pointer to the new PID parameters to apply.
 */
void pid_apply_params(volatile pid_controller_t *pid, const pid_params_t *params);

/**
 * @brief Resets PID saved state parameters to their defaults (0).
 * 
 * @param pid Pointer to the PID controller structure.
 */
void pid_reset(volatile pid_controller_t *pid);

/**
 * @brief Updates the PID controller and computes a new output.
 *
 * @param pid Pointer to the PID controller structure.
 * @param setpoint The desired target setpoint value.
 * @param measurement The current measured value.
 * @param lowerLimit (Optional) To help specify allowed PID output for rotary applications
 * @param upperLimit (Optional) To help specify allowed PID output for rotary applications
 * @param dt The time difference since the last update (in seconds).
 * @return The computed PID output.
 *
 * This function calculates the new PID output based on the error between 
 * the setpoint and the measurement. It updates the integrator and 
 * differentiator states.
 */
float pid_update(volatile pid_controller_t *pid, float setpoint, float measurement,
                 float lowerLimit, float upperLimit, float dt);

/**
 * @brief Normalizes the PID output to a new specified range.
 *
 * @param pid Pointer to the PID controller structure.
 * @param newMin The new minimum value for normalization.
 * @param newMax The new maximum value for normalization.
 * @return The normalized PID output.
 *
 * This function scales the PID output to a new range specified by 
 * `newMin` and `newMax`. Useful for applications where outputs need 
 * to be within a specific range.
 */
float pid_normalise_output(volatile pid_controller_t *pid, float newMin, float newMax);

/**
 * @brief Adds velocity feedforward (Kv * velocity) to a PID output and clamps
 *        the sum to the output limits. Lets the axis follow a moving target
 *        without waiting for position error to build up.
 *
 * @param pid       The controller (gives Kv and the output limits).
 * @param output    The PID output from pid_update().
 * @param velocity  Planned velocity of the setpoint (raw units / sec).
 * @return The combined, clamped output.
 */
float pid_add_feedforward(const volatile pid_controller_t *pid, float output, float velocity);

#endif // PID_H

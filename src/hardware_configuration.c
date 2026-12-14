/**
 * @file hardware_configuration.c
 * @brief Defines hardware configuration setup behaviour.
 */

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"

#include "hardware_configuration.h"

/* Setup GPIO configuration */
void setup_gpio() {
    // Configure I2C Communication
    i2c_init(PAN_I2C_PORT, I2C_SPEED_KHZ);
    gpio_set_function(PAN_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(PAN_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(PAN_I2C_SDA_PIN);
    gpio_pull_up(PAN_I2C_SCL_PIN);

    // Configure PWM output
    gpio_set_function(PAN_PWM_PIN, GPIO_FUNC_PWM);

    unsigned int pwmSliceNum = pwm_gpio_to_slice_num(PAN_PWM_PIN);  // Pan and tilt PWM pins are on the same slice
    pwm_config configPWM = pwm_get_default_config();
    pwm_config_set_clkdiv(&configPWM, PWM_CLK_DIVIDER);
    pwm_init(pwmSliceNum, &configPWM, true);
    pwm_set_wrap(pwmSliceNum, PWM_TOP_REG - 1);

    pwm_set_gpio_level(PAN_PWM_PIN, 0);  // Explicitly set to 0 duty cycle initially
    pwm_set_enabled(pwmSliceNum, true);

    // Configure initial motor directions
    gpio_init(PAN_MOTOR_DIR_PIN);
    gpio_set_dir(PAN_MOTOR_DIR_PIN, GPIO_OUT);
    gpio_put(PAN_MOTOR_DIR_PIN, 0);  // Default LOW, just be explicit

    // Configure limit switch pins
    gpio_init(PAN_LOWER_LIMIT_PIN);
    gpio_set_dir(PAN_LOWER_LIMIT_PIN, GPIO_IN);
    gpio_pull_up(PAN_LOWER_LIMIT_PIN);

    gpio_init(PAN_UPPER_LIMIT_PIN);
    gpio_set_dir(PAN_UPPER_LIMIT_PIN, GPIO_IN);
    gpio_pull_up(PAN_UPPER_LIMIT_PIN);

    // Configure debugging pins
    gpio_init(CONTROLS_DEBUG_PIN);
    gpio_set_dir(CONTROLS_DEBUG_PIN, GPIO_OUT);
    gpio_put(CONTROLS_DEBUG_PIN, 0);  // Default LOW, just be explicit

    gpio_init(USB_DEBUG_PIN);
    gpio_set_dir(USB_DEBUG_PIN, GPIO_OUT);
    gpio_put(USB_DEBUG_PIN, 0);  // Default LOW, just be explicit

    gpio_init(COMMS_DEBUG_PIN);
    gpio_set_dir(COMMS_DEBUG_PIN, GPIO_OUT);
    gpio_put(COMMS_DEBUG_PIN, 0);  // Default LOW, just be explicit

    gpio_init(ERROR_PIN);
    gpio_set_dir(ERROR_PIN, GPIO_OUT);
    gpio_put(ERROR_PIN, 0);  // Default LOW, just be explicit
}

/* Zero all motor PWM */
void disable_motor_outputs(void) {
    pwm_set_gpio_level(PAN_PWM_PIN, 0);
}

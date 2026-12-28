/**
 * @file hardware_configuration.c
 * @brief Defines hardware configuration setup behaviour.
 */

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"

#include "hardware_configuration.h"

static void setup_encoder_bus(i2c_inst_t *port, unsigned int sda_pin, unsigned int scl_pin) {
    i2c_init(port, I2C_SPEED_KHZ);
    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);
}

static void setup_motor(unsigned int pwm_pin, unsigned int dir_pin) {
    gpio_set_function(pwm_pin, GPIO_FUNC_PWM);

    unsigned int pwmSliceNum = pwm_gpio_to_slice_num(pwm_pin);
    pwm_config configPWM = pwm_get_default_config();
    pwm_config_set_clkdiv(&configPWM, PWM_CLK_DIVIDER);
    pwm_init(pwmSliceNum, &configPWM, true);
    pwm_set_wrap(pwmSliceNum, PWM_TOP_REG - 1);

    pwm_set_gpio_level(pwm_pin, 0);  // Explicitly set to 0 duty cycle initially
    pwm_set_enabled(pwmSliceNum, true);

    gpio_init(dir_pin);
    gpio_set_dir(dir_pin, GPIO_OUT);
    gpio_put(dir_pin, 0);  // Default LOW, just be explicit
}

static void setup_limit_switch(unsigned int pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

static void setup_debug_pin(unsigned int pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);  // Default LOW, just be explicit
}

/* Setup GPIO configuration */
void setup_gpio() {
    // Motors first, so their outputs are held at zero as early as possible.
    // Setting up a PWM slice twice (pan and tilt sharing one) is harmless here
    setup_motor(PAN_PWM_PIN, PAN_MOTOR_DIR_PIN);
#if TILT_AXIS_PRESENT
    setup_motor(TILT_PWM_PIN, TILT_MOTOR_DIR_PIN);
#endif

    setup_encoder_bus(PAN_I2C_PORT, PAN_I2C_SDA_PIN, PAN_I2C_SCL_PIN);
#if TILT_AXIS_PRESENT
    setup_encoder_bus(TILT_I2C_PORT, TILT_I2C_SDA_PIN, TILT_I2C_SCL_PIN);
#endif

    setup_limit_switch(PAN_LOWER_LIMIT_PIN);
    setup_limit_switch(PAN_UPPER_LIMIT_PIN);
#if TILT_AXIS_PRESENT
    setup_limit_switch(TILT_LOWER_LIMIT_PIN);
    setup_limit_switch(TILT_UPPER_LIMIT_PIN);
#endif

    setup_debug_pin(ERROR_DEBUG_PIN);
    setup_debug_pin(FAULT_DEBUG_PIN);
    setup_debug_pin(CONTROLS_DEBUG_PIN);
    setup_debug_pin(USB_MNT_DEBUG_PIN);
    setup_debug_pin(USB_LINK_DEBUG_PIN);
    setup_debug_pin(COMMS_DEBUG_PIN);
}

/* Zero all motor PWM */
void disable_motor_outputs(void) {
    pwm_set_gpio_level(PAN_PWM_PIN, 0);
#if TILT_AXIS_PRESENT
    pwm_set_gpio_level(TILT_PWM_PIN, 0);
#endif
}

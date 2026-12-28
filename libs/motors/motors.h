/*
 *****************************************************************************
 * File: motors.h
 * Author: Jack Cairns
 * Date: 13-07-2025
 * Brief: Motor speed limits and ESC PWM interface.
 *****************************************************************************
 */

#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

#include <driver/gpio.h>
#include <esp_err.h>

// Throttle speeds / Duty cycle's in us
#define MOTOR_SPEED_MIN   1000
#define MOTOR_SPEED_HALF  1500
#define MOTOR_SPEED_MAX   2000
// ESC update period in us: 4000 = 250 Hz. Must stay above MOTOR_SPEED_MAX with
// some low time left over. Use 20000 (50 Hz) for ESCs that reject faster PWM.
#define ESC_PWM_PERIOD_US 4000

// Most any one axis (pitch/roll/yaw) may add to or take from a motor, in us
#define MAX_MOTOR_ADJUSTMENT 150.0f

typedef enum {
    MOTOR_A,
    MOTOR_B,
    MOTOR_C,
    MOTOR_D,
    MOTOR_COUNT
} MotorIndex;

// ESC signal pins, one per motor, indexed by MotorIndex
struct motor_pins_t {
    gpio_num_t gpio[MOTOR_COUNT];
};

/**
 * @brief Initializes the MCPWM hardware to drive four ESCs with PWM signals.
 *
 * This function configures:
 * - Two MCPWM timers (one per operator group), each with a period of ESC_PWM_PERIOD_US.
 * - Four MCPWM operators (two per group), each attached to a timer.
 * - Four comparators (one per ESC) to control when the PWM signal goes LOW.
 * - Four generators mapped to GPIOs to output the PWM waveform to each ESC.
 *
 * The PWM waveform goes HIGH at the beginning of each timer cycle and LOW when
 * the comparator value is reached. This simulates RC-style PWM used by most ESCs.
 *
 * @note Must be called once during startup before using esc_pwm_set_duty_cycle().
 *
 * @param pins               GPIO of each ESC signal. Only read during this call.
 * @param initial_duty_cycle Duty cycle (us) applied to all motors as soon as the
 *                           timers start - the very first signal the ESCs see.
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for a bad pin map, or error code on failure
 */
esp_err_t esc_pwm_init(const struct motor_pins_t *pins, uint16_t initial_duty_cycle);

/**
 * @brief Updates the duty cycle (pulse width) of the selected motor's ESC.
 *
 * Sets the comparator value for the specified ESC's MCPWM generator,
 * controlling when the PWM signal transitions from HIGH to LOW.
 *
 * The input duty cycle is clamped between MOTOR_SPEED_MIN and MOTOR_SPEED_MAX.
 *
 * @param motor      Index of the motor (0 to MOTOR_COUNT - 1).
 * @param duty_cycle Desired pulse width in microseconds (typically 1000–2000 µs).
 *
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for invalid motor index,
 *         or other ESP error codes from MCPWM operations.
 *
 * @note Requires esc_pwm_init() to be called first.
 */
esp_err_t esc_pwm_set_duty_cycle(MotorIndex motor, uint16_t duty_cycle);

#endif

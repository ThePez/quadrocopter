/*
 *****************************************************************************
 * File: motor.c
 * Author: Jack Cairns
 * Date: 13-07-2025
 * Brief: ESC PWM output for the four motors.
 *****************************************************************************
 */

#include "motors.h"

#include "common_functions.h"

#include <driver/mcpwm_prelude.h>
#include <esp_log.h>

#define TAG "MOTORS"

static mcpwm_cmpr_handle_t esc_pwm_comparators[MOTOR_COUNT] = {NULL, NULL, NULL, NULL};

esp_err_t esc_pwm_init(const struct motor_pins_t *pins, uint16_t initial_duty_cycle)
{
    // Reject a bad pin map before any hardware is set up. GPIO 0 is refused because it is a
    // strapping pin, and it is what a missing entry in the initialiser reads as.
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        if (pins->gpio[i] == GPIO_NUM_0 || !GPIO_IS_VALID_OUTPUT_GPIO(pins->gpio[i])) {
            ESP_LOGE(TAG, "Motor %d has an invalid GPIO: %d", i, pins->gpio[i]);
            return ESP_ERR_INVALID_ARG;
        }

        for (uint8_t j = 0; j < i; j++) {
            if (pins->gpio[i] == pins->gpio[j]) {
                ESP_LOGE(TAG, "Motors %d and %d share GPIO %d", j, i, pins->gpio[i]);
                return ESP_ERR_INVALID_ARG;
            }
        }
    }

    // Create and configure the timers
    mcpwm_timer_handle_t pwm_timers[2] = {NULL};
    for (uint8_t i = 0; i < 2; i++) {
        mcpwm_timer_config_t pwm_timer_config = {
            .resolution_hz = 1000000,                // 1MHz
            .period_ticks = ESC_PWM_PERIOD_US,       // 4000 us motors.h
            .group_id = i,                           // Group 0/1
            .count_mode = MCPWM_TIMER_COUNT_MODE_UP, // Count up from 0 then reset to 0
            .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT   // Default clock source
        };

        CHECK_ERR(mcpwm_new_timer(&pwm_timer_config, &pwm_timers[i]), "Failed to create PWM timer");
    }

    // Connect the operators to the timers
    mcpwm_oper_handle_t operators[MOTOR_COUNT] = {NULL};
    // Operator must be in the same group as timer
    mcpwm_operator_config_t operator_configs[2] = {{.group_id = 0}, {.group_id = 1}};
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        CHECK_ERR(mcpwm_new_operator(&operator_configs[i % 2], &operators[i]),
                  "Failed to create PWM operator");
        CHECK_ERR(mcpwm_operator_connect_timer(operators[i], pwm_timers[i % 2]),
                  "Failed to connect operator to timer");
    }

    // Create and configure the Comparators and Generators
    // Latch new compare values at the start of a period.
    mcpwm_comparator_config_t cmpr_config = {.flags.update_cmp_on_tez = true};
    mcpwm_gen_handle_t generators[MOTOR_COUNT] = {};
    mcpwm_generator_config_t generator_configs[MOTOR_COUNT] = {};
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        generator_configs[i].gen_gpio_num = pins->gpio[i];
    }

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        CHECK_ERR(mcpwm_new_comparator(operators[i], &cmpr_config, &esc_pwm_comparators[i]),
                  "Failed to create PWM comparator");
        CHECK_ERR(mcpwm_new_generator(operators[i], &generator_configs[i], &generators[i]),
                  "Failed to create PWM generator");
    }

    // Configure generator actions: HIGH on timer period, LOW on compare match
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        CHECK_ERR(mcpwm_generator_set_action_on_timer_event(
                      generators[i],
                      MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                   MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)),
                  "Failed to set timer action for generator");

        CHECK_ERR(mcpwm_generator_set_action_on_compare_event(
                      generators[i],
                      MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                     esc_pwm_comparators[i], MCPWM_GEN_ACTION_LOW)),
                  "Failed to set compare action for generator");

        // Set the initial compare values
        esc_pwm_set_duty_cycle(i, initial_duty_cycle);
    }

    // Enable and start the timers
    for (uint8_t i = 0; i < 2; i++) {
        CHECK_ERR(mcpwm_timer_enable(pwm_timers[i]), "Failed to enable PWM timer");
        CHECK_ERR(mcpwm_timer_start_stop(pwm_timers[i], MCPWM_TIMER_START_NO_STOP),
                  "Failed to start PWM timer");
    }

    // Re-apply the requested startup duty cycle now the timers are running.
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {

        esc_pwm_set_duty_cycle(i, initial_duty_cycle);
    }

    ESP_LOGI(TAG, "ESC PWM initialization completed successfully");
    return ESP_OK;
}

esp_err_t esc_pwm_set_duty_cycle(MotorIndex motor, uint16_t duty_cycle)
{

    // Ensure that the motor index given is valid
    if (motor >= MOTOR_COUNT) {
        ESP_LOGE(TAG, "Invalid motor index: %d (max: %d)", motor, MOTOR_COUNT - 1);
        return ESP_ERR_INVALID_ARG;
    }

    // Limit the requested motor speed between the min/max
    duty_cycle = (uint16_t)constrainf(duty_cycle, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);

    // Update the comparator used by the specified motor
    CHECK_ERR(mcpwm_comparator_set_compare_value(esc_pwm_comparators[motor], duty_cycle),
              "Failed to set PWM duty cycle for motor");

    return ESP_OK;
}

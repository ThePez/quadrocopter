/*
 *****************************************************************************
 * File: controller_task.c
 * Author: Jack Cairns
 * Date: 16-07-2026
 * Brief: Reads joysticks and buttons, applies calibration, sends control packets.
 *****************************************************************************
 */

#include "controller_task.h"
#include "platform.h"

#include "common_functions.h"
#include "device_config.h"
#include "espnow_comm.h"
#include "indicators.h"
#include "mcp3208.h"
#include "remote.h"

#include <driver/gpio.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "CONTROLLER_TASK"

#define CONTROLLER_TASK_STACK (configMINIMAL_STACK_SIZE * 2)
#define CONTROLLER_TASK_PRIO  (tskIDLE_PRIORITY + 2)
#define CONTROLLER_DELAY      (pdMS_TO_TICKS(50))

#define ADC_MIN 0
#define ADC_MID 2048 // Throttle value with the stick centred
#define ADC_MAX 4095

#define HOVER_THROTTLE 2400 // Sent at centre, about 1350 us on the drone

// MCP3208 channels by stick direction, as the sticks are mounted on the PCB
#define PITCH_CHANNEL    0 // Joystick 1 up/down, reads low when pushed up
#define ROLL_CHANNEL     1 // Joystick 1 left/right
#define THROTTLE_CHANNEL 2 // Joystick 2 up/down, reads low when pushed up
#define YAW_CHANNEL      3 // Joystick 2 left/right
#define VBAT_CHANNEL     4 // MCP3208 channel on the battery divider

struct remote_state_t {
    enum flight_mode_t flightMode;
    uint8_t armed;
    uint8_t emergency;
};

TaskHandle_t remoteTaskHandle = NULL;

/**
 * @brief Remaps a raw ADC reading through a channel's calibration.
 *
 * @param raw Raw ADC reading.
 * @param cal The channel's calibrated minimum, centre and maximum.
 * @return The corrected reading.
 */
static uint16_t apply_joystick_cal(uint16_t raw, struct nvs_joystick_cal_t cal)
{
    double adcMid = (ADC_MIN + ADC_MAX) / 2.0;
    double corrected = (raw < cal.centre) ? mapf(raw, cal.min, cal.centre, ADC_MIN, adcMid)
                                          : mapf(raw, cal.centre, cal.max, adcMid, ADC_MAX);
    return (uint16_t)constrainf(corrected, ADC_MIN, ADC_MAX);
}

/**
 * @brief Handles the periodic tick.
 *
 * Triggers an ADC read, applies the calibration, handles the arm and re-arm logic from the
 * joystick-press gesture, and sends the resulting control packet to the drone.
 *
 * @param state       The remote's state.
 * @param notifyValue Notification bits that woke the task.
 * @param packet      Packet that is filled in and sent.
 */
static void handle_timer_tick(struct remote_state_t *state, uint32_t notifyValue,
                              struct wifi_packet_t *packet)
{
    // Notify the MCPx task to perform an ADC reading, then wait for the reply
    xTaskNotify(mcpxTaskHandle, 0, eNoAction);
    uint16_t adcValues[MCP3208_MAX_CHANNELS];
    if (xQueueReceive(mcpxQueue, adcValues, CONTROLLER_DELAY) != pdTRUE) {
        return;
    }

    indicators_set_remote_battery(adcValues[VBAT_CHANNEL]);

    // Correct each channel's raw reading for its calibrated centre/travel
    // before anything downstream (arming check, packet fill) uses it
    struct nvs_remote_cfg_t cfg;
    remote_config_snapshot(&cfg);
    struct nvs_joystick_cal_t throttleCal = cfg.throttle;
    struct nvs_joystick_cal_t pitchCal = cfg.pitch;
    struct nvs_joystick_cal_t rollCal = cfg.roll;
    struct nvs_joystick_cal_t yawCal = cfg.yaw;

    uint16_t pitch = ADC_MAX - apply_joystick_cal(adcValues[PITCH_CHANNEL], pitchCal);
    uint16_t roll = apply_joystick_cal(adcValues[ROLL_CHANNEL], rollCal);
    uint16_t yaw = apply_joystick_cal(adcValues[YAW_CHANNEL], yawCal);

    uint16_t throttle = ADC_MAX - apply_joystick_cal(adcValues[THROTTLE_CHANNEL], throttleCal);

    // Centre gives 0; each half of the travel is linear
    throttle = (throttle < ADC_MID) ? 0 : mapf(throttle, ADC_MID, ADC_MAX, 0, ADC_MAX);

    // Check if now armed
    if (!state->armed && (notifyValue & MODE_BUTTON_BIT) && (notifyValue & EMERGENCY_BUTTON_BIT)) {
        if (!state->emergency) {
            state->armed = 1;
            ESP_LOGW(TAG, "REMOTE ARMED - communication is now enabled.");
        } else if (throttle < 50) {
            state->emergency = 0;
            state->armed = 1;
            ESP_LOGW(TAG, "REMOTE REARMED - communication is now enabled.");
        }

        if (state->armed) {
            // Consume the ARMING bits now that arming has happened
            xTaskNotifyWait(MODE_BUTTON_BIT | EMERGENCY_BUTTON_BIT, 0, NULL, 0);
        }
    }

    struct remote_telemetry_t *wifiData = &packet->data.remote;
    wifiData->flight_mode = state->flightMode;
    wifiData->throttle = (state->emergency) ? 0 : throttle;
    wifiData->pitch = pitch;
    wifiData->roll = roll;
    wifiData->yaw = yaw;

    // Send the resulting packet to the drone
    if (state->armed) {
        esp_now_send_packet(drone_mac, packet);
    }

    if (state->emergency) {
        state->armed = 0;
    }
}

/**
 * @brief Toggles the flight mode (and the status LED) on a mode-button press, if armed.
 *
 * @param state The remote's state.
 */
static void handle_mode_button(struct remote_state_t *state)
{
    if (!state->armed) {
        return;
    }

    state->flightMode = (state->flightMode != ACRO) ? ACRO : STABILISE;
    gpio_set_level(PIN_MODE_LED, (state->flightMode == ACRO) ? 1 : 0);
    ESP_LOGI(TAG, "Flight Mode %s", (state->flightMode == STABILISE) ? "Stabilise" : "Acro");

    // Consume the set MODE bit
    xTaskNotifyWait(MODE_BUTTON_BIT, 0, NULL, 0);
}

/**
 * @brief Sets the emergency flag on an emergency-button press, if armed.
 *
 * @param state The remote's state.
 */
static void handle_emergency_button(struct remote_state_t *state)
{
    if (!state->armed) {
        return;
    }

    state->emergency = 1;
    ESP_LOGE(TAG, "Emergancy");

    // Consume the set MODE & EMERGENCY bits
    xTaskNotifyWait(MODE_BUTTON_BIT | EMERGENCY_BUTTON_BIT, 0, NULL, 0);
}

/**
 * @brief Main remote task.
 *
 * Waits until the queues exist, sets up the status LED, then waits for notifications from the
 * button interrupts and the periodic timer and handles each one.
 *
 * @param pvParams Unused task argument.
 */
static void remote_controller(void *pvParams)
{
    (void)pvParams;
    struct wifi_packet_t packet = {.packet_id = REMOTE};

    // Idle until all queue's are created
    while (!mcpxQueue || !wifiQueue) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    struct remote_state_t state = {.flightMode = STABILISE};
    uint32_t notifyValue;

    // Initialize status LED
    gpio_config_t led_config = {.mode = GPIO_MODE_OUTPUT,
                                .pin_bit_mask = (1ULL << PIN_MODE_LED),
                                .pull_up_en = GPIO_PULLUP_DISABLE,
                                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                                .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&led_config);
    gpio_set_level(PIN_MODE_LED, 0); // Start with LED off for STABILISE mode

    ESP_LOGW(TAG, "Waiting to be armed, press both joysticks.");

    while (1) {
        xTaskNotifyWait(0, TIMER_BIT, &notifyValue, portMAX_DELAY);
        if (notifyValue & MODE_BUTTON_BIT) {
            handle_mode_button(&state);
        }

        if (notifyValue & EMERGENCY_BUTTON_BIT) {
            handle_emergency_button(&state);
        }

        if (notifyValue & TIMER_BIT) {
            handle_timer_tick(&state, notifyValue, &packet);
        }

        indicators_set_state(state.armed, state.emergency, state.flightMode);
    }
}

esp_err_t controller_task_init(void)
{
    BaseType_t result = xTaskCreate(remote_controller, "REMOTE_TASK", CONTROLLER_TASK_STACK, NULL,
                                    CONTROLLER_TASK_PRIO, &remoteTaskHandle);
    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

/*
 *****************************************************************************
 * File: input_task.c
 * Author: Jack Cairns
 * Date: 05-07-2026
 * Brief: Receives remote packets, maps stick input to commands, sends config acks.
 *****************************************************************************
 */

#include "input_task.h"

#include "common_functions.h"
#include "drone.h"
#include "espnow_comm.h"
#include "pid_task.h"

#include <esp_log.h>
#include <esp_rom_crc.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#define TAG "INPUT_TASK"

#define INPUT_TASK_STACK (configMINIMAL_STACK_SIZE * 2)
#define INPUT_TASK_PRIO  (tskIDLE_PRIORITY + 2)

static TaskHandle_t inputTaskHandle = NULL;
static TaskHandle_t ackTaskHandle = NULL;

static QueueHandle_t ackQueue = NULL;

// The pilot's latest command, as one consistent set. input_task publishes it, everyone else peeks.
static QueueHandle_t commandQueue = NULL;

void input_task_get_command(struct target_parameters_t *out)
{
    // The telemetry timer can fire before input_task_init() has created the queue
    if (!commandQueue || xQueuePeek(commandQueue, out, 0) != pdTRUE) {
        memset(out, 0, sizeof(*out));
    }
}

// Handles a remote data update
static void handle_remote_update(struct remote_telemetry_t *remote)
{
    struct nvs_drone_cfg_t cfg;
    drone_config_snapshot(&cfg);
    float minThrottle = (float)cfg.min_throttle;
    float maxThrottle = (float)cfg.max_throttle;
    float maxRate = (float)cfg.max_rate;

    struct target_parameters_t cmd;
    float reading = mapf(remote->throttle, ADC_MIN, ADC_MAX, minThrottle, maxThrottle);
    cmd.throttle = (reading < minThrottle + 20) ? minThrottle : reading;
    // Pitch Input
    reading = mapf(remote->pitch, ADC_MIN, ADC_MAX, -maxRate, maxRate);
    cmd.pitch = (fabsf(reading) < 5) ? 0 : reading;
    // Roll Input
    reading = mapf(remote->roll, ADC_MIN, ADC_MAX, -maxRate, maxRate);
    cmd.roll = (fabsf(reading) < 5) ? 0 : reading;
    // Yaw Input (inverted due to physical position of joystick on remote)
    reading = -mapf(remote->yaw, ADC_MIN, ADC_MAX, -maxRate, maxRate);
    cmd.yaw = (fabsf(reading) < 5) ? 0 : reading;

    // Publish the whole command at once (replaces the previous one)
    xQueueOverwrite(commandQueue, &cmd);

    // Arm only with the throttle stick down, and never while the angle failsafe is
    // active. This also applies after a lost link: when packets resume the drone
    // stays disarmed until the stick is lowered, so it can't spin up on its own.
    uint8_t justArmed = 0;
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    droneData.lastRemoteTime = esp_timer_get_time();
    if (!droneData.armed && !(droneData.status_mask & ANGLE_FAIL) &&
        cmd.throttle < minThrottle + IDLE_OFFSET) {
        droneData.armed = 1;
        justArmed = 1;
    }

    xSemaphoreGive(droneData.mutex);
    if (justArmed) {
        ESP_LOGI(TAG, "Armed");
    }

    // Flight mode
    set_flight_mode((remote->flight_mode == ACRO) ? ACRO : STABILISE);
}

static void send_bridge_ack(enum esp_now_packet_id type, uint16_t status)
{
    struct wifi_packet_t packet = {.packet_id = type};
    packet.data.result.status = status;
    xQueueSendToBack(ackQueue, &packet, 0);
}

// Replies to a DRONE_CFG_GET: the three PID groups and the drone config as reports, then the
// DRONE_CFG_ACK that tells the GUI the reply is complete. Everything goes through ackQueue, so the
// packets leave in this order.
static void send_config_reports(void)
{
    struct nvs_drone_cfg_t cfg;
    drone_config_snapshot(&cfg);

    const struct {
        struct nvs_pid_cfg_t gains;
        uint16_t axis; // 0 = Pitch & Roll, 1 = Yaw
        uint16_t mode; // 0 = Rate, 1 = Angle
    } groups[3] = {
        {cfg.rate_pitch_roll, 0, 0},
        {cfg.rate_yaw, 1, 0},
        {cfg.angle_pitch_roll, 0, 1},
    };

    for (int i = 0; i < 3; i++) {
        struct wifi_packet_t packet = {.packet_id = PID_REPORT};
        packet.data.pid_config =
            (struct pid_config_telemetry_t){.kp = groups[i].gains.kp,
                                            .ki = groups[i].gains.ki,
                                            .kd = groups[i].gains.kd,
                                            .d_alpha = groups[i].gains.dtermAlpha,
                                            .axis = groups[i].axis,
                                            .mode = groups[i].mode};
        xQueueSendToBack(ackQueue, &packet, 0);
    }

    struct wifi_packet_t packet = {.packet_id = DRONE_CFG_REPORT};
    packet.data.drone_config = (struct drone_config_telemetry_t){
        .max_rate = cfg.max_rate,
        .max_angle = cfg.max_angle,
        .fail_angle = cfg.fail_angle,
        .min_throttle = cfg.min_throttle,
        .max_throttle = cfg.max_throttle,
        .coms_timeout_us = (uint32_t)cfg.coms_timeout_us,
        .low_voltage = cfg.low_voltage,
        .critical_voltage = cfg.critical_voltage,
        .gyro_alpha = cfg.gyro_alpha,
    };
    xQueueSendToBack(ackQueue, &packet, 0);

    send_bridge_ack(DRONE_CFG_ACK, ESP_OK);
}

static void ack_task(void *pvParams)
{
    ARG_UNUSED(pvParams);

    struct wifi_packet_t packet = {0};

    while (1) {
        xQueueReceive(ackQueue, &packet, portMAX_DELAY);
        xSemaphoreTake(wifiSendSemaphore, portMAX_DELAY);
        esp_err_t result = esp_now_send_packet(bridge_mac, &packet);
        if (result != ESP_OK) {
            xSemaphoreGive(wifiSendSemaphore);
        }
    }
}

// Main input task loop: blocks on wifiQueue and dispatches REMOTE, PID_CONFIG,
// DRONE_CONFIG, CONFIG_SAVE and DRONE_CFG_GET packets to their respective handlers.
static void input_control(void *pvParams)
{
    ARG_UNUSED(pvParams);

    struct wifi_packet_t packet = {0};
    esp_err_t err = ESP_OK;

    // Wait for the radio queue to be initialised (should already be done by this point)
    while (!wifiQueue) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    ESP_LOGI(TAG, "Input Task Setup");

    while (1) {
        if (xQueueReceive(wifiQueue, &packet, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        switch (packet.packet_id) {
        case REMOTE:
            handle_remote_update(&packet.data.remote);
            break;

        case PID_CONFIG:
            ESP_LOGI(TAG, "PID Coefficient update");
            err = pid_handle_config_update(&packet.data.pid_config);
            send_bridge_ack(PID_ACK, err);
            break;

        case DRONE_CFG:
            ESP_LOGI(TAG, "Drone config update");
            err = drone_config_handle_update(&packet.data.drone_config);
            send_bridge_ack(DRONE_CFG_ACK, err);
            break;

        case DRONE_CFG_STORE:
            err = drone_config_handle_save();
            send_bridge_ack(DRONE_CFG_ACK, err);
            break;

        case DRONE_CFG_GET:
            ESP_LOGI(TAG, "Drone config requested");
            send_config_reports();
            break;

        default:
            ESP_LOGW(TAG, "Unexpected packet id %d", packet.packet_id);
            break;
        }
    }
}

esp_err_t input_task_init(void)
{
    ackQueue = xQueueCreate(10, sizeof(struct wifi_packet_t));
    commandQueue = xQueueCreate(1, sizeof(struct target_parameters_t));
    BaseType_t result = xTaskCreatePinnedToCore(input_control, "INPUT_TASK", INPUT_TASK_STACK, NULL,
                                                INPUT_TASK_PRIO, &inputTaskHandle, (BaseType_t)0);
    BaseType_t res2 = xTaskCreatePinnedToCore(ack_task, "ACK_TASK", INPUT_TASK_STACK, NULL,
                                              INPUT_TASK_PRIO, &ackTaskHandle, (BaseType_t)0);
    return (result == pdPASS && res2 == pdPASS && ackQueue && commandQueue) ? ESP_OK : ESP_FAIL;
}

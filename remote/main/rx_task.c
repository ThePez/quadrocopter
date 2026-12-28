/*
 *****************************************************************************
 * File: rx_task.c
 * Author: Jack Cairns
 * Date: 16-07-2026
 * Brief: Receives ESP-NOW packets sent to the remote and returns config acks.
 *****************************************************************************
 */

#include "rx_task.h"

#include "common_functions.h"
#include "espnow_comm.h"
#include "indicators.h"
#include "remote.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#define TAG "RX_TASK"

#define RX_TASK_STACK (configMINIMAL_STACK_SIZE * 2)
#define RX_TASK_PRIO  (tskIDLE_PRIORITY + 2)

static TaskHandle_t ackTaskHandle = NULL;

static QueueHandle_t ackQueue = NULL;

/**
 * @brief Queues an acknowledgement for the bridge.
 *
 * @param type   Acknowledgement packet id to send (for example REMOTE_CFG_ACK).
 * @param status 0 on success, otherwise the error code to report.
 */
static void send_bridge_ack(enum esp_now_packet_id type, uint16_t status)
{
    struct wifi_packet_t packet = {.packet_id = type};
    packet.data.result.status = status;
    xQueueSendToBack(ackQueue, &packet, 0);
}

/**
 * @brief Task that sends the queued acknowledgements and reports to the bridge, one at a time.
 *
 * Waits for wifiSendSemaphore before each send so the radio is never overrun.
 *
 * @param pvParams Unused task argument.
 */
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

/**
 * @brief Converts a joystick calibration from its NVS shape to the wire format.
 *
 * @param cal Calibration stored on the remote.
 * @return The same calibration in the wire structure.
 */
static struct joystick_cal_telemetry_t to_wire_cal(struct nvs_joystick_cal_t cal)
{
    return (struct joystick_cal_telemetry_t){.min = cal.min, .centre = cal.centre, .max = cal.max};
}

/**
 * @brief Answers a REMOTE_CFG_GET request.
 *
 * Queues the remote's config as a report, then the REMOTE_CFG_ACK that tells the GUI the reply is
 * complete.
 */
static void send_config_report(void)
{
    struct nvs_remote_cfg_t cfg;
    remote_config_snapshot(&cfg);

    struct wifi_packet_t packet = {.packet_id = REMOTE_CFG_REPORT};
    packet.data.remote_config = (struct remote_config_telemetry_t){
        .voltage_cal_multiplier = (float)cfg.voltage_cal_multiplier,
        .low_voltage = cfg.low_voltage,
        .critical_voltage = cfg.critical_voltage,
        .throttle = to_wire_cal(cfg.throttle),
        .pitch = to_wire_cal(cfg.pitch),
        .roll = to_wire_cal(cfg.roll),
        .yaw = to_wire_cal(cfg.yaw),
    };
    xQueueSendToBack(ackQueue, &packet, 0);

    send_bridge_ack(REMOTE_CFG_ACK, ESP_OK);
}

/**
 * @brief Task that handles the packets sent to the remote.
 *
 * Records drone battery reports, applies live updates, saves to flash and answers read requests, acknowledging each.
 *
 * @param pvParameters Unused task argument.
 */
static void rx_task(void *pvParameters)
{
    ARG_UNUSED(pvParameters);
    struct wifi_packet_t packet;
    esp_err_t err = ESP_OK;

    while (1) {
        xQueueReceive(wifiQueue, &packet, portMAX_DELAY);
        switch (packet.packet_id) {
        case POWER:
            indicators_set_drone_power(&packet.data.power);
            break;

        case REMOTE_CFG:
            err = remote_config_handle_update(&packet.data.remote_config);
            send_bridge_ack(REMOTE_CFG_ACK, err);
            break;

        case REMOTE_CFG_STORE:
            err = remote_config_handle_save();
            send_bridge_ack(REMOTE_CFG_ACK, err);
            break;

        case REMOTE_CFG_GET:
            send_config_report();
            break;

        default:
            ESP_LOGW(TAG, "Unexpected packet id %d", packet.packet_id);
            break;
        }
    }
}

esp_err_t rx_task_init(void)
{
    ackQueue = xQueueCreate(10, sizeof(struct wifi_packet_t));
    BaseType_t result = xTaskCreate(rx_task, "RX_TASK", RX_TASK_STACK, NULL, RX_TASK_PRIO, NULL);
    BaseType_t res2 = xTaskCreatePinnedToCore(ack_task, "ACK_TASK", RX_TASK_STACK, NULL,
                                              RX_TASK_PRIO, &ackTaskHandle, (BaseType_t)0);
    return (result == pdPASS && res2 == pdPASS && ackQueue) ? ESP_OK : ESP_FAIL;
}

/*
 *****************************************************************************
 * File: bridge.c
 * Author: Jack Cairns
 * Date: 08-07-2026
 * Brief: USB serial <-> ESP-NOW bridge between the config GUI, drone and remote.
 *****************************************************************************
 */

#include "common_functions.h"
#include "espnow_comm.h"

#include <driver/uart.h>
#include <esp_log.h>
#include <esp_now.h>
#include <esp_rom_crc.h>
#include <esp_system.h>

#define TAG      "BRIDGE"
#define UART_NUM UART_NUM_0
#define BUF_SIZE 1024

// READ States
#define MAGIC_0_REC 0
#define MAGIC_1_REC 1
#define PAYLOAD_REC 2
#define CRC_CHECK   3

#define UART_MAGIC_0 0xAA
#define UART_MAGIC_1 0x55

// Frames a sensor telemetry payload with a magic header and CRC16, then writes it to UART.
static void uart_comm_write_frame(uart_port_t port, const struct wifi_packet_t *packet)
{
    const uint8_t MAGIC[2] = {UART_MAGIC_0, UART_MAGIC_1};
    uart_write_bytes(port, &MAGIC, sizeof(MAGIC));
    uart_write_bytes(port, packet, sizeof(struct wifi_packet_t));
}

// Blocking state machine that reads a config-update frame off UART
static void uart_comm_read_frame(uart_port_t port, struct wifi_packet_t *packet,
                                 TickType_t byte_timeout)
{
    uint8_t byte = 0;
    uint8_t state = 0;
    int len = 0;

    // State machine for where the read is at
    while (1) {

        switch (state) {
        case MAGIC_0_REC:
            if (uart_read_bytes(port, &byte, 1, portMAX_DELAY) != 1) {
                continue;
            }

            state = (byte == UART_MAGIC_0) ? MAGIC_1_REC : MAGIC_0_REC;
            continue;

        case MAGIC_1_REC:
            if (uart_read_bytes(port, &byte, 1, portMAX_DELAY) != 1) {
                continue;
            }

            state = (byte == UART_MAGIC_1) ? PAYLOAD_REC : MAGIC_0_REC;
            continue;

        case PAYLOAD_REC:
            len = uart_read_bytes(port, (uint8_t *)packet, sizeof(struct wifi_packet_t),
                                  byte_timeout);
            state = (len == sizeof(struct wifi_packet_t)) ? CRC_CHECK : MAGIC_0_REC;
            continue;

        case CRC_CHECK:
            if (packet->crc16 !=
                esp_rom_crc16_le(0, (uint8_t *)&packet->data, sizeof(union packet_data))) {
                state = MAGIC_0_REC;
                continue;
            }

            return;
        }
    }
}

// Forwards SENSOR packets received from the drone over ESP-NOW out to the laptop via UART.
static void telemetry_task(void *pvParameters)
{

    struct wifi_packet_t telemetry;

    while (1) {
        // Check for telemetry from drone (ESP-NOW -> UART)
        if (xQueueReceive(wifiQueue, &telemetry, portMAX_DELAY) == pdTRUE) {
            switch (telemetry.packet_id) {
            case SENSOR:
            case DRONE_CFG_ACK:
            case REMOTE_CFG_ACK:
            case PID_ACK:
            case PID_REPORT:
            case DRONE_CFG_REPORT:
            case REMOTE_CFG_REPORT:
                uart_comm_write_frame(UART_NUM, &telemetry);
                break;
            }
        }
    }
}

// Maps a GUI-originated config packet_id to the ESP-NOW peer it targets.
static const uint8_t *config_packet_target(uint8_t packet_id)
{
    switch (packet_id) {
    case PID_CONFIG:
    case DRONE_CFG:
    case DRONE_CFG_STORE:
    case DRONE_CFG_GET:
        return drone_mac;

    case REMOTE_CFG:
    case REMOTE_CFG_STORE:
    case REMOTE_CFG_GET:
        return remote_mac;

    default:
        return NULL;
    }
}

// Reads config-update frames from the laptop over UART.
static void uart_task(void *pvParameters)
{

    struct wifi_packet_t packet;

    while (1) {
        uart_comm_read_frame(UART_NUM, &packet, pdMS_TO_TICKS(100));

        const uint8_t *target = config_packet_target(packet.packet_id);
        if (target == NULL) {
            ESP_LOGW(TAG, "Unrecognised config packet id %d", packet.packet_id);
            continue;
        }

        ESP_LOGI(TAG, "Config packet %d received", packet.packet_id);

        // Forward to the appropriate device
        if (xSemaphoreTake(wifiSendSemaphore, pdMS_TO_TICKS(100)) == pdTRUE) {
            esp_err_t result = esp_now_send_packet(target, &packet);
            if (result != ESP_OK) {
                ESP_LOGW(TAG, "Config update send failed");
                xSemaphoreGive(wifiSendSemaphore);
            }
        }
    }
}

// Initialises hardware for the bridge device.
static esp_err_t hardware_init(void)
{
    // Configure UART
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    CHECK_ERR(uart_param_config(UART_NUM, &uart_config), "Uart param config failed");
    CHECK_ERR(uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0),
              "Uart driver install failed");

    const uint8_t *macs[] = {drone_mac, remote_mac};
    // Initialize ESP-NOW (connect to drone and remote)
    CHECK_ERR_NO_LOG(esp_now_module_init(macs, 2));
    // Success
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 Bridge Starting...");
    if (hardware_init() != ESP_OK) {
        ESP_LOGE(TAG, "Hardware initialisation failed, restarting");
        esp_restart();
    }

    ESP_LOGI(TAG, "Bridge initialised");
    // Disable all future logging
    esp_log_level_set("*", ESP_LOG_NONE);

    // Start Tasks
    xTaskCreate(uart_task, "uart_task", 4096, NULL, 5, NULL);
    xTaskCreate(telemetry_task, "telemetry_task", 4096, NULL, 5, NULL);
}

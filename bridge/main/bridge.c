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
typedef enum {
    MAGIC_0_REC,
    MAGIC_1_REC,
    PAYLOAD_REC,
    CRC_CHECK,
} REAT_STATE;

#define UART_MAGIC_0 0xAA
#define UART_MAGIC_1 0x55

/**
 * @brief Writes one packet to the PC as a framed UART message.
 *
 * The frame is the two magic bytes 0xAA 0x55 followed by the whole packet, exactly as it was
 * received over ESP-NOW (its CRC16 travels inside the packet).
 *
 * @param port   UART port to write to.
 * @param packet Packet to forward to the PC.
 */
static void uart_comm_write_frame(uart_port_t port, const struct wifi_packet_t *packet)
{
    const uint8_t MAGIC[2] = {UART_MAGIC_0, UART_MAGIC_1};
    uart_write_bytes(port, &MAGIC, sizeof(MAGIC));
    uart_write_bytes(port, packet, sizeof(struct wifi_packet_t));
}

/**
 * @brief Blocks until one valid frame has been read from the PC.
 *
 * Runs a small state machine: hunt for the two magic bytes, read a whole packet, then check its
 * CRC16 over the data union. A short read or a bad CRC starts the hunt again, so the function only
 * returns with a packet that passed the check.
 *
 * @param port         UART port to read from.
 * @param packet       Receives the packet (valid once the function returns).
 * @param byte_timeout Time to wait for the packet bytes after the magic bytes, in ticks.
 */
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

/**
 * @brief Maps a packet id sent by the PC to the ESP-NOW peer it is meant for.
 *
 * @param packet_id Packet id of the frame received from the PC.
 * @return MAC address of the drone or the remote, or NULL if the id is not a config request.
 */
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

/**
 * @brief Task that forwards packets received over ESP-NOW out to the PC over UART.
 *
 * Blocks on wifiQueue. Telemetry, config acknowledgements and config reports are passed on
 * unchanged; any other packet id is dropped.
 *
 * @param pvParameters Unused task argument.
 */
static void telemetry_task(void *pvParameters)
{

    struct wifi_packet_t telemetry;

    while (1) {
        // Check for telemetry from drone (ESP-NOW -> UART)
        if (xQueueReceive(wifiQueue, &telemetry, portMAX_DELAY) == pdTRUE) {
            // Only forward packet types that are meant for the GUI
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
            default:
                break;
            }
        }
    }
}

/**
 * @brief Task that reads config frames from the PC and forwards each to the right device.
 *
 * Each valid frame is sent over ESP-NOW to the drone or remote chosen by config_packet_target().
 * Unknown ids are logged and dropped.
 *
 * @param pvParameters Unused task argument.
 */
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

/**
 * @brief Initialises the bridge hardware: the UART to the PC and ESP-NOW with the drone and remote.
 *
 * @return ESP_OK on success, or an error code from the first step that failed.
 */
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

/**
 * @brief Bridge entry point.
 *
 * Initialises the hardware (restarting the chip if that fails), silences all further logging so it
 * cannot disturb the UART link to the PC, and starts the two forwarding tasks.
 */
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

/*
 ******************************************************************************
 * File: espnow_comm.c
 * Author: Jack Cairns
 * Date: 17-01-2026
 * Brief: ESP-NOW setup and packet send/receive with CRC checking.
 ******************************************************************************
 */

#include "espnow_comm.h"

#include "common_functions.h"
#include "device_config.h"

#include <esp_event.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_rom_crc.h>
#include <esp_wifi.h>
#include <string.h>

#define TAG "ESPNOW"

// Use only when flashing to the proto boards.
// #define PROTO_BOARD_

// DRONE's MAC ADDRESS
const uint8_t drone_mac[ESP_NOW_ETH_ALEN] = 
#ifdef PROTO_BOARD_
{0xD8, 0x13, 0x2A, 0x2C, 0x4D, 0x74};
#else
{0xC8, 0x8A, 0x7B, 0xAC, 0xD9, 0x20};
#endif

// REMOTE's MAC ADDRESS
const uint8_t remote_mac[ESP_NOW_ETH_ALEN] =
#ifdef PROTO_BOARD_ 
{0x10, 0x06, 0x1C, 0xF2, 0x42, 0xA4};
#else
{0x7C, 0xD5, 0x44, 0x61, 0x43, 0x20};
#endif

// Bridge MAC ADDRESS
const uint8_t bridge_mac[ESP_NOW_ETH_ALEN] = {0x58, 0x8C, 0x81, 0xCA, 0x5F, 0x80};

// Encryption keys
// PMK (Primary Master Key) - must be same on both devices
const uint8_t pmk_key[ESP_NOW_KEY_LEN] = {0x9F, 0x3C, 0x8A, 0x2D, 0x7B, 0x14, 0xE6, 0xF0,
                                          0xA5, 0xC9, 0xD2, 0xB1, 0x20, 0x29, 0xFF, 0x67};
// LMK (Local Master Key) - must be same for this peer relationship
const uint8_t lmk_key[ESP_NOW_KEY_LEN] = {0x4A, 0x7E, 0x1D, 0x9C, 0x0F, 0x6B, 0x2A, 0x8E,
                                          0x5D, 0x3C, 0x91, 0xB4, 0xFB, 0xDF, 0x19, 0x88};

// Queue for recieving packets
QueueHandle_t wifiQueue = NULL;
SemaphoreHandle_t wifiSendSemaphore = NULL;

/**
 * @brief Returns a readable name for a MAC address, for log messages.
 *
 * @param mac MAC address to look up, or NULL.
 * @return "drone", "remote", "bridge", or "unknown".
 */
static const char *peer_name(const uint8_t *mac)
{
    if (mac == NULL) {
        return "unknown";
    }

    if (memcmp(mac, drone_mac, ESP_NOW_ETH_ALEN) == 0) {
        return "drone";
    }

    if (memcmp(mac, remote_mac, ESP_NOW_ETH_ALEN) == 0) {
        return "remote";
    }

    if (memcmp(mac, bridge_mac, ESP_NOW_ETH_ALEN) == 0) {
        return "bridge";
    }

    return "unknown";
}

esp_err_t esp_now_send_packet(const uint8_t *addr, struct wifi_packet_t *packet)
{
    // Add the CRC before sending
    packet->crc16 = esp_rom_crc16_le(0, (uint8_t *)&packet->data, sizeof(union packet_data));
    return esp_now_send(addr, (uint8_t *)packet, sizeof(struct wifi_packet_t));
}

/**
 * @brief ESP-NOW send-complete callback.
 *
 * Gives wifiSendSemaphore back so the next packet can be sent, and logs a warning if the packet was
 * not delivered.
 *
 * @param mac_addr MAC address the packet was sent to.
 * @param status   Whether the send succeeded.
 */
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    xSemaphoreGive(wifiSendSemaphore);
    if (status != ESP_NOW_SEND_SUCCESS) {
        ESP_LOGW(TAG, "MESSAGE NOT DELIVERED to %s", peer_name(mac_addr));
    }
}

/**
 * @brief ESP-NOW receive callback.
 *
 * Rejects anything that is not exactly one packet or whose CRC16 does not match, then posts the
 * packet to wifiQueue without waiting.
 *
 * @param recv_info Information about the sender
 * @param data      The received bytes.
 * @param len       Number of bytes received.
 */
static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    // Reject anything that isn't exactly one packet, before reading any of it
    if (len != (int)sizeof(struct wifi_packet_t)) {
        ESP_LOGW(TAG, "Wrong size wifi packet recieved (%d bytes), from %s", len,
                 peer_name(recv_info->src_addr));
        return;
    }

    struct wifi_packet_t *packet = (struct wifi_packet_t *)data;

    // Check CRC16 value
    if (packet->crc16 != esp_rom_crc16_le(0, (uint8_t *)&packet->data, sizeof(union packet_data))) {
        // Invalid Packet
        ESP_LOGW(TAG, "Invalid wifi packet recieved, CRC mismatch");
        return;
    }

    // No waiting
    if (xQueueSendToBack(wifiQueue, packet, 0) != pdTRUE) {
        ESP_LOGI(TAG, "Packet recieved but not posted");
    }
}

/**
 * @brief Brings up WiFi in station mode on the fixed ESP-NOW channel, with power save disabled.
 *
 * @return ESP_OK on success, or an error code from the first step that failed.
 */
static esp_err_t wifi_init(void)
{
    CHECK_ERR(esp_netif_init(), "netif init failed");
    CHECK_ERR(esp_event_loop_create_default(), "event loop failed");

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    CHECK_ERR(esp_wifi_init(&cfg), "wifi init failed");
    CHECK_ERR(esp_wifi_set_storage(WIFI_STORAGE_RAM), "storage init failed");
    CHECK_ERR(esp_wifi_set_mode(WIFI_MODE_STA), "mode set failed");

    CHECK_ERR(esp_wifi_start(), "wifi not started");

    // Disable modem sleep - power save delays/drops ESP-NOW RX between DTIM wakeups
    CHECK_ERR(esp_wifi_set_ps(WIFI_PS_NONE), "Wifi power save disable failed");

    CHECK_ERR(esp_wifi_set_channel(9, WIFI_SECOND_CHAN_NONE), "Wifi channel not set");

    ESP_LOGI(TAG, "Wifi initialised");

    return ESP_OK;
}

/**
 * @brief Initialises ESP-NOW and registers the peers.
 *
 * Sets the primary master key, registers the send and receive callbacks, and adds each peer with
 * encryption enabled.
 *
 * @param peer_addr MAC addresses (6 bytes each) of the peers to add.
 * @param num_peers Number of addresses in peer_addr.
 * @return ESP_OK on success, or an error code from the first step that failed.
 */
static esp_err_t espnow_init(const uint8_t *peer_addr[], uint8_t num_peers)
{
    // Initialize ESP-NOW
    CHECK_ERR(esp_now_init(), "init failed");

    // Set PMK after initialization
    CHECK_ERR(esp_now_set_pmk(pmk_key), "PMK failed");

    // Register the callback functions
    CHECK_ERR(esp_now_register_send_cb(espnow_send_cb), "send cb register failed");
    CHECK_ERR(esp_now_register_recv_cb(espnow_recv_cb), "recieve cb register failed");

    // Add peer with encryption enabled
    esp_now_peer_info_t peer_info = {
        .channel = 0,         // Channel
        .ifidx = WIFI_IF_STA, // WIFI interface
        .encrypt = true       // Encryption enabled
    };

    // Copy in the LMK
    memcpy(peer_info.lmk, lmk_key, ESP_NOW_KEY_LEN);

    // Add all peers
    for (uint8_t i = 0; i < num_peers; i++) {
        // Copy in the mac address
        memcpy(peer_info.peer_addr, peer_addr[i], ESP_NOW_ETH_ALEN);
        CHECK_ERR(esp_now_add_peer(&peer_info), "peer add failed");
    }

    ESP_LOGI(TAG, "ESP-NOW initialized with encryption, %d peer(s) added", num_peers);
    return ESP_OK;
}

esp_err_t esp_now_module_init(const uint8_t *peer_addr[], uint8_t num_peers)
{
    // Ensure NVS is initialised
    CHECK_ERR_NO_LOG(nvs_init());

    // Initialise WiFi
    CHECK_ERR_NO_LOG(wifi_init());

    wifiQueue = xQueueCreate(10, sizeof(struct wifi_packet_t));
    if (wifiQueue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    wifiSendSemaphore = xSemaphoreCreateBinary();
    if (wifiSendSemaphore == NULL) {
        return ESP_ERR_NO_MEM;
    }

    // Initial state
    xSemaphoreGive(wifiSendSemaphore);

    // Initialise ESP-NOW
    CHECK_ERR_NO_LOG(espnow_init(peer_addr, num_peers));

    return ESP_OK;
}

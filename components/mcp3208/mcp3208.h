/*
 ******************************************************************************
 * File: mcp3208.h
 * Author: Jack Cairns
 * Date: 01-07-2025
 * Brief: Interface for the MCP3208 12-bit SPI ADC driver.
 * REFERENCE: None
 ******************************************************************************
 */

#ifndef MCP3208_H
#define MCP3208_H

#include <driver/spi_master.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#define MCPx_CS_PIN_DRONE  33 // Drone
#define MCPx_CS_PIN_REMOTE 22 // Remote

#define MCP3208_SPI_START (1 << 10)
#define MCP3208_SINGLE    1
#define MCP3208_DIFF      0

// Channel control bits
#define MCP3208_CHANNEL_0    0x0
#define MCP3208_CHANNEL_1    0x1
#define MCP3208_CHANNEL_2    0x2
#define MCP3208_CHANNEL_3    0x3
#define MCP3208_CHANNEL_4    0x4
#define MCP3208_CHANNEL_5    0x5
#define MCP3208_CHANNEL_6    0x6
#define MCP3208_CHANNEL_7    0x7
#define MCP3208_MAX_CHANNELS 8

#define MCP3208_SINGLE_CHANNEL_MASK(channel)       (0x0600 | ((channel & 0x0007) << 6))
#define MCP3208_DIFFERENTIAL_CHANNEL_MASK(channel) (0x0400 | ((channel & 0x0007) << 6))

/**
 * @brief Starts the FreeRTOS task that reads the MCP3208 ADC.
 *
 * Stores the settings for the task (the SPI mutex, the channels to sample, the SPI host and the
 * chip-select pin) and creates it. Readings are produced on request: notify mcpxTaskHandle, then
 * receive from mcpxQueue.
 *
 * @param spiMutex Pointer to the SPI mutex that gives exclusive access to the bus.
 * @param channels Bitmask of the channels to sample (bit n = channel n).
 * @param spiHost  SPI host the MCP3208 is connected to.
 * @param cs       GPIO number of the chip-select pin.
 * @return ESP_OK if the task was created, ESP_FAIL otherwise.
 */
esp_err_t mcpx_task_init(SemaphoreHandle_t *spiMutex, uint8_t channels, spi_host_device_t spiHost,
                         uint8_t cs);

extern TaskHandle_t mcpxTaskHandle;
extern QueueHandle_t mcpxQueue;

#endif

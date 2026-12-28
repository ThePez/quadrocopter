/*
 *****************************************************************************
 * File: common_functions.h
 * Author: Jack Cairns
 * Brief: ESP32 and ESP32-S3 compatible common functions
 *****************************************************************************
 */

#ifndef COMMON_H
#define COMMON_H

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_err.h>
#include <esp_log.h>

#define ARG_UNUSED(arg) ((void)arg)

// Handle differences between ESP32 and ESP32-S3
#ifdef CONFIG_IDF_TARGET_ESP32

#define HSPI_HOST_COMPAT HSPI_HOST
#define VSPI_HOST_COMPAT VSPI_HOST

#else
// ESP32-S3, ESP32-C3, etc use SPI2/SPI3 naming
#define HSPI_HOST_COMPAT SPI2_HOST
#define VSPI_HOST_COMPAT SPI3_HOST

#endif

#define CHECK_ERR(code, msg, ...)                                                                  \
    do {                                                                                           \
        esp_err_t _err = (code);                                                                   \
        if (_err != ESP_OK) {                                                                      \
            ESP_LOGE(TAG, msg, ##__VA_ARGS__);                                                     \
            return _err;                                                                           \
        }                                                                                          \
    } while (0)

#define CHECK_ERR_NO_LOG(code)                                                                     \
    do {                                                                                           \
        esp_err_t _err = (code);                                                                   \
        if (_err != ESP_OK) {                                                                      \
            return _err;                                                                           \
        }                                                                                          \
    } while (0)

enum flight_mode_t {
    ACRO,     // ACRO is rate control (FPV mode)
    STABILISE // STABILISE is standard mode (angles)
};

// GPIOs of one SPI bus
struct spi_pins_t {
    gpio_num_t miso;
    gpio_num_t mosi;
    gpio_num_t clk;
};

/**
 * @brief Initializes the specified SPI bus (HSPI or VSPI) and its access mutex.
 *
 * Configures the bus on the given MISO/MOSI/CLK pins by calling
 * spi_bus_initialize(). Each bus is only set up once per boot: a repeat call
 * for the same host does nothing (its pins are ignored) and returns ESP_OK.
 * Not safe to call from two tasks at the same time.
 *
 * @param host The SPI host to initialize (e.g., HSPI_HOST_COMPAT or VSPI_HOST_COMPAT).
 * @param pins GPIOs of the bus. Only read during this call.
 * @return ESP_OK on success or if already set up, ESP_ERR_INVALID_ARG for an unknown host,
 *         ESP_ERR_NO_MEM if the mutex could not be created, or an error from the SPI driver.
 */
esp_err_t spi_bus_setup(spi_host_device_t host, const struct spi_pins_t *pins);

/**
 * @brief Logs a snapshot of all FreeRTOS tasks (name, state, priority, stack, ID) via printf.
 *
 * @return ESP_OK on success, ESP_FAIL if the buffer allocation for vTaskList() failed.
 */
esp_err_t print_task_stats(void);

/**
 * @brief Linearly maps a value from one range to another.
 *
 * @param x       Input value.
 * @param in_min  Lower bound of the input range.
 * @param in_max  Upper bound of the input range.
 * @param out_min Lower bound of the output range.
 * @param out_max Upper bound of the output range.
 * @return x rescaled from [in_min, in_max] into [out_min, out_max].
 */
float mapf(float x, float in_min, float in_max, float out_min, float out_max);

/**
 * @brief Clamps a value to the inclusive range [min, max].
 *
 * @param value Input value.
 * @param min   Lower bound.
 * @param max   Upper bound.
 * @return value, or min/max if it falls outside the range.
 */
float constrainf(float value, float min, float max);

extern SemaphoreHandle_t spiHMutex;
extern SemaphoreHandle_t spiVMutex;

#endif

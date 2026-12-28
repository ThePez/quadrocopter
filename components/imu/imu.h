/*
 *****************************************************************************
 * File: imu.h
 * Author: Jack Cairns
 * Date: 20-07-2025
 * Brief: Interface for the BNO08x IMU task.
 *****************************************************************************
 */

#ifndef IMU_H
#define IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

struct imu_packet_t {
    float pitchAngle; // deg
    float pitchRate;  // deg/s
    float rollAngle;  // deg
    float rollRate;   // deg/s
    float yawAngle;   // deg
    float yawRate;    // deg/s
};

// SPI host and GPIOs wired to the BNO08x
struct imu_pins_t {
    spi_host_device_t host;
    gpio_num_t mosi;
    gpio_num_t miso;
    gpio_num_t sclk;
    gpio_num_t cs;
    gpio_num_t intr; // HINT
    gpio_num_t rst;
};

/**
 * @brief Starts the FreeRTOS task that initializes and services the BNO08x IMU.
 *
 * Spawns a task which creates imuQueue, performs the IMU hardware init,
 * enables the gyro-integrated rotation vector report, and registers a
 * callback that publishes an imu_packet_t to imuQueue on every report.
 * imuQueue only ever holds the newest sample (older ones are overwritten).
 *
 * @note imuQueue is not valid until the spawned task has run - callers
 *       should wait briefly before using it.
 *
 * @param pins SPI host and GPIOs of the sensor. Only read during this call.
 * @return ESP_OK if the task was created, ESP_FAIL otherwise.
 */
esp_err_t imu_init(const struct imu_pins_t *pins);

extern QueueHandle_t imuQueue;

#ifdef __cplusplus
}
#endif
#endif

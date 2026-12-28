/*
 *****************************************************************************
 * File: drone.h
 * Author: Jack Cairns
 * Date: 27-06-2025
 * Brief: Drone state, constants and interface (config, failsafes, battery).
 *****************************************************************************
 */

#ifndef DRONE_H
#define DRONE_H

#include "common_functions.h"
#include "device_config.h"
#include "protocol.h"

#include <stdint.h>

#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#define ADC_MIN 0
#define ADC_MAX 4095

#define ANGLE_FAIL (1 << 0)
#define COMS_FAIL  (1 << 1)

// Throttle this far above min_throttle (us) counts as "stick up": below it the
// motors are stopped, and the drone will only arm with the stick below it
#define IDLE_OFFSET 50.0f

// Voltage divider constants
#define R1                        470000.0f        // 470k ohms
#define R2                        100000.0f        // 100k ohms
#define VOLTAGE_MULTIPLIER        ((R1 + R2) / R2) // 5.7
#define NON_CALIBRATED_MULTIPLIER 0.805861f        // mV per count: 3300 / 4095

struct drone_state_t {
    int64_t lastRemoteTime;
    enum flight_mode_t mode;
    uint16_t battery;
    uint8_t armed;
    uint8_t status_mask;
    SemaphoreHandle_t mutex;
};

// Shared drone state, guarded by its own mutex
extern struct drone_state_t droneState;

/**
 * @brief Brings up the full drone flight system.
 *
 * Creates the config mutex and loads the drone config from flash (seeding it from the compiled
 * defaults on first boot or a version change), then initializes the battery-voltage ADC, the IMU
 * task, ESP-NOW (paired with the remote and bridge), ESC PWM output, the droneState mutex, the
 * periodic telemetry and battery-check timer callbacks, and finally starts the input and PID
 * control tasks.
 *
 * @return ESP_OK on success, or an error code from the first step that failed.
 */
esp_err_t init_drone(void);

/**
 * @brief Copies the currently-live drone config (gains included) into `out`.
 *
 * Taken under the config mutex, so the copy is consistent. This is what the drone is running now,
 * which equals what is in flash unless a live update has not been saved yet.
 *
 * @param out Receives the copy.
 */
void drone_config_snapshot(struct nvs_drone_cfg_t *out);

/**
 * @brief Applies a DRONE_CONFIG update (failsafe/throttle/battery constants) live.
 *
 * Range-checks the values first, then writes them into the live config under the config mutex
 * and tells the PID task to reload. Does not touch flash: a later drone_config_flash_save() is
 * what persists the change.
 *
 * @param packet New values to apply.
 * @return ESP_OK on success, or ESP_ERR_INVALID_ARG if a value is out of range (nothing is
 *         applied).
 */
esp_err_t drone_config_general_update(struct drone_config_telemetry_t *packet);

/**
 * @brief Applies a PID gain update to one group live (not flash).
 *
 * `packet->axis` and `packet->mode` select the group (0/0 rate pitch-roll, 1/0 rate yaw, any/1
 * angle pitch-roll). The update is range-checked first (NaN and negative gains are rejected), then
 * written into the live config under the config mutex. The PID task is told to reload its gains
 * and to reset its controllers. A later drone_config_flash_save() persists the change.
 *
 * @param packet PID update carrying the new gains, the D-term filter coefficient and the group.
 * @return ESP_OK on success, or ESP_ERR_INVALID_ARG if a value is out of range (nothing is
 *         applied).
 */
esp_err_t drone_config_pid_update(const struct pid_config_telemetry_t *packet);

/**
 * @brief Persists the currently-live droneCfg (gains included) to flash.
 *
 * Snapshots droneCfg under the config mutex, then hands that snapshot to
 * device_config_save() as the new flash contents.
 *
 * @return ESP_OK on success, or the error from the flash write.
 */
esp_err_t drone_config_flash_save(void);

/**
 * @brief Brings up ESC programming mode instead of normal flight.
 *
 * Drives all 4 ESCs to max throttle immediately on startup (required by most
 * ESCs to enter their programming menu), pairs ESP-NOW with the remote only,
 * and starts the input task plus a task that mirrors the remote's throttle
 * input straight to the ESCs, bypassing flight control entirely.
 *
 * @return ESP_OK on success, or an error code from the first failing step.
 */
esp_err_t init_esc_programming(void);

#endif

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
#include "espnow_comm.h"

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
#define R1                        46400.0f         // 46.4k ohms
#define R2                        9840.0f          // 9.84k ohms
#define VOLTAGE_MULTIPLIER        ((R1 + R2) / R2) // ~5.715
#define NON_CALIBRATED_MULTIPLIER 0.000805861f     // 3.3 / 4095

struct drone_config_t {
    int64_t lastRemoteTime;
    enum flight_mode_t mode;
    uint16_t battery;
    uint8_t armed;
    uint8_t status_mask;
    SemaphoreHandle_t mutex;
};

// Shared drone state, guarded by droneData.mutex (written by input_task and pid_task, read by
// pid_task and drone.c).
extern struct drone_config_t droneData;

/**
 * @brief Brings up the full drone flight system.
 *
 * Initializes ESC PWM output, the battery-voltage ADC, the IMU task, ESP-NOW
 * (paired with the remote and bridge), the droneData mutex, the
 * periodic telemetry and battery-check timer callbacks, and finally starts
 * the input and PID control tasks.
 *
 * @return ESP_OK on success, or an error code from the first failing step.
 */
esp_err_t init_drone(void);

/**
 * @brief Applies a DRONE_CONFIG update (failsafe/throttle/battery constants) live.
 *
 * Writes straight into droneCfg under cfgMutex; does not touch flash. A
 * later drone_config_handle_save() is what persists the change.
 *
 * @param packet New values to apply.
 */
esp_err_t drone_config_handle_update(struct drone_config_telemetry_t *packet);

/**
 * @brief Copies the currently-live droneCfg (gains included) into `out`.
 *
 * Taken under cfgMutex, so the copy is consistent. This is what the drone is running now,
 * which equals what is in flash unless a live update has not been saved yet.
 */
void drone_config_snapshot(struct nvs_drone_cfg_t *out);

/**
 * @brief Writes one PID group's gains into the live drone config (not flash), under cfgMutex.
 *
 * `packet->axis` / `packet->mode` select the group (the caller has validated them); `dAlpha` is the
 * already-clamped D-term filter coefficient. A later drone_config_handle_save() persists it.
 */
void drone_config_set_pid(const struct pid_config_telemetry_t *packet, float dAlpha);

/**
 * @brief Persists the currently-live droneCfg (gains included) to flash.
 *
 * Snapshots droneCfg under cfgMutex, then hands that snapshot to
 * device_config_save() as the new flash contents.
 */
esp_err_t drone_config_handle_save(void);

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

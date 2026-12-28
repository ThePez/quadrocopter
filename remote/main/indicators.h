/*
 *****************************************************************************
 * File: indicators.h
 * Author: Jack Cairns
 * Date: 28-12-2026
 * Brief: Shows the remote's status on the e-paper screen and the low battery LED.
 *****************************************************************************
 */

#ifndef INDICATORS_H_
#define INDICATORS_H_

#include "common_functions.h"
#include "protocol.h"

#include <esp_err.h>

#include <stdint.h>

/**
 * @brief Sets up the low battery LED and starts the task that drives it and the screen.
 *
 * The e-paper driver must already be running. Call before any task that reports status.
 *
 * @return ESP_OK on success, or an error code from the first step that failed.
 */
esp_err_t indicators_init(void);

/**
 * @brief Records what the controller is doing.
 *
 * @param armed      1 when the remote is sending commands.
 * @param emergency  1 after the emergency stop, until re-armed.
 * @param flightMode Selected flight mode.
 */
void indicators_set_state(uint8_t armed, uint8_t emergency, enum flight_mode_t flightMode);

/**
 * @brief Adds one reading of the remote's battery sense channel to its average.
 *
 * @param raw 12-bit ADC reading of VBAT_SENSE.
 */
void indicators_set_remote_battery(uint16_t raw);

/**
 * @brief Records a POWER packet from the drone. It also marks the link as up.
 *
 * @param power Battery voltage and warning thresholds, all in mV.
 */
void indicators_set_drone_power(const struct power_data_telemetry_t *power);

#endif

/*
 *****************************************************************************
 * File: input_task.h
 * Author: Jack Cairns
 * Date: 05-07-2026
 * Brief: Interface for the remote-input and config-ack task.
 *****************************************************************************
 */

#ifndef INPUT_TASK_H
#define INPUT_TASK_H

#include <esp_err.h>

// The pilot's command as the drone interprets it: sticks as a rate in deg/s, throttle in us.
struct target_parameters_t {
    float pitch;
    float roll;
    float yaw;
    float throttle;
};

/**
 * @brief Starts the task that consumes incoming ESP-NOW packets from wifiQueue.
 *
 * Handles REMOTE packets by mapping raw joystick/throttle ADC values into
 * the pilot's command (read it with input_task_get_command()) and updating the flight mode;
 * PID_CONFIG packets via pid_handle_config_update(); DRONE_CONFIG packets via
 * drone_config_handle_update(); and CONFIG_SAVE via drone_config_handle_save().
 * Pinned to core 0.
 *
 * @return ESP_OK if the task was created, ESP_FAIL otherwise.
 */
esp_err_t input_task_init(void);

/**
 * @brief Copies the pilot's latest command (sticks as deg/s, throttle in us) into `out`.
 *
 * The command travels through a one-deep queue, so the copy is always one consistent set from a
 * single remote packet, and the caller can take one snapshot per control cycle. Never blocks. If
 * no remote packet has arrived yet (or the input task has not started), `out` is all zeros.
 *
 * @param out Receives the command.
 */
void input_task_get_command(struct target_parameters_t *out);

#endif

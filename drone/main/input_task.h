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
 * @brief Copies the pilot's latest command (sticks as deg/s, throttle in us) into `out`.
 *
 * The command travels through a one-deep queue, so the copy is always one consistent set from a
 * single remote packet, and the caller can take one snapshot per control cycle. Never blocks. If
 * no remote packet has arrived yet (or the input task has not started), `out` is all zeros.
 *
 * @param out Receives the command.
 */
void input_task_get_commands(struct target_parameters_t *out);

/**
 * @brief Starts the task that consumes incoming ESP-NOW packets from wifiQueue.
 *
 * Handles REMOTE packets by mapping raw joystick/throttle ADC values into the pilot's command
 * (read it with input_task_get_commands()) and updating the flight mode; PID_CONFIG packets via
 * drone_config_pid_update(); DRONE_CFG packets via drone_config_general_update(); DRONE_CFG_STORE
 * via drone_config_flash_save(); and DRONE_CFG_GET by sending the current config back. Also starts
 * the task that sends the replies to the bridge. Pinned to core 0.
 *
 * @return ESP_OK if the tasks were created, ESP_ERR_NO_MEM if a queue could not be created, or
 *         ESP_FAIL if a task could not be created.
 */
esp_err_t input_task_init(void);

#endif

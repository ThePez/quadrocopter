/*
 *****************************************************************************
 * File: pid_task.h
 * Author: Jack Cairns
 * Date: 05-07-2026
 * Brief: Interface for the flight control task and live PID/config updates.
 *****************************************************************************
 */

#ifndef PID_TASK_H
#define PID_TASK_H

// #include "common_functions.h"
#include "protocol.h"
#include "imu.h"

#include <esp_err.h>

struct pid_final_t {
    float pitch_pid;
    float roll_pid;
    float yaw_pid;
};

struct pwm_t {
    uint16_t motorA;
    uint16_t motorB;
    uint16_t motorC;
    uint16_t motorD;
};

// What the PID task last computed, as one consistent set (all from the same control cycle).
struct pid_snapshot_t {
    struct imu_packet_t attitude; // filtered IMU angles and rates
    struct pid_final_t pid;       // PID outputs (us)
    struct pwm_t motors;          // ESC duty cycles (us)
};

/**
 * @brief Starts the PID control task.
 *
 * Pins the control task to core 1. The task runs one control cycle per IMU
 * sample (it blocks on imuQueue) - each cycle filters the gyro rates, checks
 * failsafes, runs the rate/angle PID loops, and updates the ESC duty cycles.
 * If the IMU stops reporting, the motors are stopped.
 *
 * @return ESP_OK if the task was created, ESP_FAIL otherwise.
 */
esp_err_t pid_task_init(void);

/**
 * @brief Copies the PID task's latest state into `out`.
 *
 * The state is passed through a one-deep queue, so the copy is always a consistent set from a
 * single control cycle (at most one cycle old). Never blocks. If nothing has been published yet
 * (the PID task has not started), `out` is zeroed.
 *
 * @param out Receives the snapshot.
 */
void pid_task_get_snapshot(struct pid_snapshot_t *out);

/**
 * @brief Tells the PID task that droneCfg has changed.
 *
 * The PID task works from its own copy of the config; call this after
 * writing droneCfg so it re-reads the values on its next cycle.
 */
void pid_task_drone_config_changed(void);

/**
 * @brief Tells the PID task to clear its controllers on its next cycle.
 *
 * Called when the flight mode changes and when PID gains are updated, so no integrator or
 * derivative state from the old mode or old gains carries over. If both a config reload and a
 * reset are pending, the reload happens first.
 */
void pid_task_reset_controllers(void);

/**
 * @brief Returns the longest gap between control cycles since the last call.
 *
 * Reading it resets the measurement. A healthy loop reports roughly the IMU
 * report period (2500 us); an IMU stall reports the stall timeout.
 *
 * @return Worst-case interval in microseconds, saturated at 65535.
 */
uint16_t pid_task_take_loop_dt_max_us(void);

#endif

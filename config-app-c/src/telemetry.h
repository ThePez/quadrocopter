/*
 *****************************************************************************
 * File: telemetry.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Decoded telemetry samples and the reader thread interface.
 *****************************************************************************
 */

/*
 * Decoded telemetry samples and the background thread that produces them.
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>

#include "protocol.h"

/* Column order matches the session CSV files. */
enum Field {
    F_PITCH_ANGLE,
    F_ROLL_ANGLE,
    F_YAW_ANGLE,
    F_PITCH_RATE,
    F_ROLL_RATE,
    F_YAW_RATE,
    F_MODE,
    F_PITCH_PID,
    F_ROLL_PID,
    F_YAW_PID,
    F_MOTOR_FL,
    F_MOTOR_BL,
    F_MOTOR_BR,
    F_MOTOR_FR,
    F_BATTERY,
    F_LOOP_DT_MAX_US,
    F_CMD_PITCH,
    F_CMD_ROLL,
    F_CMD_YAW,
    F_CMD_THROTTLE,
    F_COUNT
};

extern const char *const FIELD_NAMES[F_COUNT];

typedef struct {
    double t;         /* seconds, now_s() clock */
    float v[F_COUNT]; /* indexed by enum Field */
} Sample;

/**
 * @brief Converts a telemetry packet from the wire into a Sample.
 *
 * On the wire motor_a..d are FL, BL, BR, FR.
 *
 * @param s Receives the sample.
 * @param w The packet payload.
 * @param t Time the packet arrived, in seconds.
 */
void sample_from_wire(Sample *s, const struct sensor_telemetry_t *w, double t);

/* A config acknowledgement or config report relayed by the bridge. */
typedef struct {
    uint8_t id;      /* PID_ACK, DRONE_CFG_ACK, REMOTE_CFG_ACK, or PID_REPORT, DRONE_CFG_REPORT,
                        REMOTE_CFG_REPORT */
    uint16_t status; /* acks only: 0 = applied; otherwise the firmware's esp_err_t */
    union packet_data data; /* reports only: the settings the device sent (see protocol.h) */
} AckEvent;

typedef struct Telemetry Telemetry;

/**
 * @brief Starts a reader thread on a serial port.
 *
 * The caller keeps ownership of the descriptor and must call telemetry_stop() before closing it.
 *
 * @param fd The open serial port.
 * @return The reader state, or NULL on failure.
 */
Telemetry *telemetry_start(int fd);

/**
 * @brief Stops the reader thread and frees its state.
 *
 * Joins the thread, so call it before closing the descriptor.
 *
 * @param t The telemetry state.
 */
void telemetry_stop(Telemetry *t);

/**
 * @brief Moves queued samples out of the reader's queue, oldest first.
 *
 * @param t   The telemetry state.
 * @param out Receives the samples.
 * @param max Capacity of `out`.
 * @return The number of samples.
 */
int telemetry_poll(Telemetry *t, Sample *out, int max);

/**
 * @brief Moves queued acks and reports out of the reader's queue, oldest first.
 *
 * @param t   The telemetry state.
 * @param out Receives the events.
 * @param max Capacity of `out`.
 * @return The number of events.
 */
int telemetry_poll_acks(Telemetry *t, AckEvent *out, int max);

/**
 * @brief Reports that the serial read failed (for example the USB cable was unplugged).
 *
 * Returns true exactly once per failure; the reason is copied into `err`.
 *
 * @param t      The telemetry state.
 * @param err    Receives a message describing the failure.
 * @param errlen Size of `err` in bytes.
 * @return true if the link was lost since the last call.
 */
bool telemetry_lost(Telemetry *t, char *err, size_t errlen);

#endif

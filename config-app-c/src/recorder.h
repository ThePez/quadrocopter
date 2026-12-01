/*
 *****************************************************************************
 * File: recorder.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface for session recording and loading.
 *****************************************************************************
 */

/*
 * Session recording (CSV out) and loading (CSV in).
 *
 * File format (one line per sample, plus event marks):
 *
 *   # started,2026-11-10T14:03:22
 *   time_s,pitch_angle,roll_angle,...
 *   0.0132,1.2,...
 *   # event,12.431,Sent Pitch / Roll Rate: Kp=0.2000 ...
 *   # config,0.2150,Drone reports config: max_throttle=1600 ...   (the settings in use, see below)
 */
#ifndef RECORDER_H
#define RECORDER_H

#include <stdbool.h>
#include <stdio.h>

#include "telemetry.h"

typedef struct {
    FILE *file;
    double start; /* now_s() when recording began */
    int unflushed;
    int rows;
    char path[512];
} Recorder;

/**
 * @brief Checks whether a recording is in progress.
 *
 * @param r The recorder.
 * @return true if a file is open.
 */
bool recorder_active(const Recorder *r);

/**
 * @brief Opens a new recording file.
 *
 * The file is <dir>/session_YYYYMMDD_HHMMSS.csv. The directory is created if needed, and any
 * recording already in progress is stopped first.
 *
 * @param r      The recorder.
 * @param dir    Directory for the file.
 * @param err    Receives a message describing the failure.
 * @param errlen Size of `err` in bytes.
 * @return 0 on success, or -1 with `err` filled in.
 */
int recorder_start(Recorder *r, const char *dir, char *err, size_t errlen);

/**
 * @brief Writes one telemetry sample as a row.
 *
 * The time is relative to the start of the recording. The file is flushed every 50 rows.
 *
 * @param r The recorder.
 * @param s The sample.
 */
void recorder_add(Recorder *r, const Sample *s);

/**
 * @brief Writes an event mark, shown on the session plots.
 *
 * @param r    The recorder.
 * @param text Text of the mark (newlines are replaced by spaces).
 */
void recorder_event(Recorder *r, const char *text);

/**
 * @brief Writes a "# config" line: a setting the devices were running.
 *
 * These are asked for when recording starts. Unlike events they are not drawn on the plots; they
 * are plain notes in the file.
 *
 * @param r    The recorder.
 * @param text Text of the note (newlines are replaced by spaces).
 */
void recorder_config(Recorder *r, const char *text);

/**
 * @brief Closes the recording file.
 *
 * @param r The recorder.
 * @return true if one was open.
 */
bool recorder_stop(Recorder *r);

/* ---- Loading ---- */

typedef struct {
    double t;
    char text[128];
} SessionEvent;

typedef struct {
    char path[512];
    int count;
    double *t;           /* time_s column */
    float *col[F_COUNT]; /* NULL if the file has no such column */
    SessionEvent *events;
    int nevents;
    double duration;
} Session;

/**
 * @brief Loads a recording from a CSV file.
 *
 * Columns are matched by name, so files with missing or extra columns still load. Event marks are
 * loaded too; "# config" lines are skipped.
 *
 * @param s      The session.
 * @param path   Path of the CSV file.
 * @param err    Receives a message describing the failure.
 * @param errlen Size of `err` in bytes.
 * @return 0 on success, or -1 with `err` filled in.
 */
int session_load(Session *s, const char *path, char *err, size_t errlen);

/**
 * @brief Frees a loaded session.
 *
 * @param s The session.
 */
void session_free(Session *s);

#endif

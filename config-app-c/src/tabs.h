/*
 *****************************************************************************
 * File: tabs.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: State structs and entry points for every tab.
 *****************************************************************************
 */

/*
 * Per-tab state and entry points. Each tab lives in its own tab_*.c file.
 */
#ifndef TABS_H
#define TABS_H

#include <stdbool.h>

#include "attitude3d.h"
#include "plot.h"
#include "recorder.h"
#include "telemetry.h"
#include "ui.h"

struct App;

/* ---- Telemetry ---- */

typedef struct {
    int sub; /* 0 = overview (angles, rates, PID, motors), 1..5 = one plot (those four, then
                controls) */
    Plot angles, rates, pid, motors, controls;
    Attitude3D att;
} TelemetryTab;

/**
 * @brief Creates the live plots and the 3D view for the Telemetry tab.
 *
 * @param t The tab's state.
 */
void telemetry_tab_init(TelemetryTab *t);

/**
 * @brief Frees the plots and the 3D view.
 *
 * @param t The tab's state.
 */
void telemetry_tab_free(TelemetryTab *t);
/* Limits needed to show the pilot's commands as a percentage of stick travel. */
typedef struct {
    float max_rate;                   /* deg/s at full stick */
    float min_throttle, max_throttle; /* us at the bottom / top of the throttle stick */
} StickScale;

/**
 * @brief Feeds one telemetry sample to the live plots and the 3D view.
 *
 * The Controls plot shows the pilot's commands as a percentage of stick travel, using the limits
 * from the Drone Config tab.
 *
 * @param t     The tab's state.
 * @param s     The sample.
 * @param scale Stick limits used to scale the commands.
 */
void telemetry_tab_push(TelemetryTab *t, const Sample *s, StickScale scale);

/**
 * @brief Draws the Telemetry tab: the toolbar, the plots, the 3D view and the live values.
 *
 * @param app  The application state.
 * @param area Area of the window to draw into.
 */
void telemetry_tab_draw(struct App *app, Rectangle area);

/* ---- PID tuning ---- */

/* State of a group's last Send: waiting for the drone's ack, or not confirmed. */
enum {
    PID_SENT_IDLE,
    PID_SENT_PENDING,
    PID_SENT_FAILED
};

typedef struct {
    struct App *app;
    int axis, mode; /* axis: 0 = pitch/roll, 1 = yaw; mode: 0 = rate, 1 = angle */
    const char *title;
    const char *defaults_prefix; /* e.g. "RATE_PITCH_ROLL" */
    NumField kp, ki, kd, alpha;
    bool sent_valid; /* have the values below been sent live? */
    double sent_kp, sent_ki, sent_kd, sent_alpha;
    char current[128]; /* the gains the drone last confirmed */
    bool current_set;
    int state;         /* PID_SENT_* for the most recent Send */
    char attempt[128]; /* that Send's gains, shown while it is unconfirmed */
} PidGroup;

typedef struct {
    PidGroup group[3]; /* rate P/R, rate yaw, angle P/R */
} PidTab;

/**
 * @brief Sets up the three PID groups with their starting values from the defaults.
 *
 * @param t   The tab's state.
 * @param app The application state.
 */
void pid_tab_init(PidTab *t, struct App *app);

/**
 * @brief Handles one PID group's gains as reported by the drone.
 *
 * With `show` they are put on screen and treated as what the drone is running; without it they are
 * only noted in the recording and the fields are left alone.
 *
 * @param t    The tab's state.
 * @param r    The report.
 * @param show true to update the fields, false to only note it in the recording.
 * @return The group's index (0 rate pitch/roll, 1 rate yaw, 2 angle pitch/roll), or -1 if the
 *         report does not match a group.
 */
int pid_tab_apply_report(PidTab *t, const struct pid_config_telemetry_t *r, bool show);

/**
 * @brief Draws the PID tab: the three gain cards, the toolbar and the live response plots.
 *
 * @param app  The application state.
 * @param area Area of the window to draw into.
 */
void pid_tab_draw(struct App *app, Rectangle area);

/* ---- Drone config ---- */

#define DRONE_FIELDS 9

typedef struct {
    struct App *app;
    NumField f[DRONE_FIELDS];
    bool sent_valid;
    double sent[DRONE_FIELDS];
} DroneTab;

/**
 * @brief Sets up the Drone Config fields with their starting values from the defaults.
 *
 * @param t   The tab's state.
 * @param app The application state.
 */
void drone_tab_init(DroneTab *t, struct App *app);

/**
 * @brief Handles the drone's config as reported by the drone.
 *
 * With `show` it is put on screen and treated as what the drone is running; without it it is only
 * noted in the recording and the fields are left alone.
 *
 * @param t    The tab's state.
 * @param r    The report.
 * @param show true to update the fields, false to only note it in the recording.
 */
void drone_tab_apply_report(DroneTab *t, const struct drone_config_telemetry_t *r, bool show);

/**
 * @brief Returns the max rate and throttle range as set on the Drone Config tab.
 *
 * @param t The tab's state.
 * @return The limits used to show stick commands as a percentage.
 */
StickScale drone_tab_stick_scale(const DroneTab *t);

/**
 * @brief Draws the Drone Config tab: the field cards, the action bar and the live plots.
 *
 * @param app  The application state.
 * @param area Area of the window to draw into.
 */
void drone_tab_draw(struct App *app, Rectangle area);

/* ---- Remote config ---- */

typedef struct {
    struct App *app;
    NumField voltage[3];     /* cal multiplier, low, critical */
    NumField joystick[4][3]; /* channel (throttle, pitch, roll, yaw) x (min, centre, max) */
    bool sent_valid;
    double sent_voltage[3];
    double sent_joystick[4][3];
} RemoteTab;

/**
 * @brief Sets up the Remote Config fields with their starting values from the defaults.
 *
 * @param t   The tab's state.
 * @param app The application state.
 */
void remote_tab_init(RemoteTab *t, struct App *app);

/**
 * @brief Handles the remote's config as reported by the remote.
 *
 * With `show` it is put on screen and treated as what the remote is running; without it it is only
 * noted in the recording and the fields are left alone.
 *
 * @param t    The tab's state.
 * @param r    The report.
 * @param show true to update the fields, false to only note it in the recording.
 */
void remote_tab_apply_report(RemoteTab *t, const struct remote_config_telemetry_t *r, bool show);

/**
 * @brief Draws the Remote Config tab: the battery and joystick calibration cards.
 *
 * @param app  The application state.
 * @param area Area of the window to draw into.
 */
void remote_tab_draw(struct App *app, Rectangle area);

/* ---- Console ---- */

#define LOG_LINES 2000
#define LOG_LEN   200

typedef struct {
    char (*lines)[LOG_LEN]; /* ring buffer, LOG_LINES entries */
    int head, count;
    int scroll_up; /* lines scrolled away from the bottom (0 = following) */
} ConsoleTab;

/**
 * @brief Allocates the log's ring buffer.
 *
 * @param t The tab's state.
 */
void console_tab_init(ConsoleTab *t);

/**
 * @brief Frees the log's ring buffer.
 *
 * @param t The tab's state.
 */
void console_tab_free(ConsoleTab *t);

/**
 * @brief Adds a line to the log.
 *
 * The oldest line is dropped when the log is full. If the user has scrolled back, the view is kept
 * steady.
 *
 * @param t    The tab's state.
 * @param line The line to add (already timestamped).
 */
void console_tab_add(ConsoleTab *t, const char *line);

/**
 * @brief Draws the Console tab: the scrolling log and its Clear button.
 *
 * @param app  The application state.
 * @param area Area of the window to draw into.
 */
void console_tab_draw(struct App *app, Rectangle area);

/* ---- Session viewer ---- */

#define SESSION_PLOTS 8

typedef struct {
    bool open;
    Session session;
    PlotView view;
    Plot plot[SESSION_PLOTS];
    int sub;
} SessionTab;

/**
 * @brief Sets up the session viewer with nothing loaded.
 *
 * @param t The tab's state.
 */
void session_tab_init(SessionTab *t);

/**
 * @brief Closes the loaded session, if any.
 *
 * @param t The tab's state.
 */
void session_tab_free(SessionTab *t);

/**
 * @brief Loads a recording and shows it in the Session tab.
 *
 * On failure an error dialog is shown and the previous session (if any) is left alone.
 *
 * @param app  The application state.
 * @param path Path of the CSV file.
 */
void session_tab_open(struct App *app, const char *path);

/**
 * @brief Closes the loaded session and frees its plots.
 *
 * @param t The tab's state.
 */
void session_tab_close(SessionTab *t);

/**
 * @brief Draws the Session tab: the signal-group selector, the summary and the zoomable plot.
 *
 * @param app  The application state.
 * @param area Area of the window to draw into.
 */
void session_tab_draw(struct App *app, Rectangle area);

#endif

/*
 *****************************************************************************
 * File: app.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Shared application state and the connection / send / save interface.
 *****************************************************************************
 */

/*
 * Application state shared by main.c and every tab, plus the connection,
 * logging, sending and defaults-saving operations they all use.
 */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "recorder.h"
#include "store.h"
#include "tabs.h"
#include "telemetry.h"
#include "uart.h"

/* Injected by the Makefile; the fallbacks assume you run from config-app-c/. */
#ifndef REPO_DIR
#define REPO_DIR ".."
#endif
#ifndef APP_DIR
#define APP_DIR "."
#endif

#define SESSIONS_DIR       APP_DIR "/sessions"
#define USER_DEFAULTS_PATH APP_DIR "/user_defaults.json"

#define BAUD_LIST_TEXT "9600;115200;230400;460800"
extern const int BAUD_RATES[4];

typedef enum {
    TS_NONE,
    TS_RECEIVING,
    TS_TIMEOUT
} TelemetryStatus;

/* TAB_SESSION is only offered while a session file is loaded. */
enum MainTab {
    TAB_TELEMETRY,
    TAB_PID,
    TAB_DRONE,
    TAB_REMOTE,
    TAB_CONSOLE,
    TAB_SESSION,
    TAB_COUNT
};
#define TAB_COUNT_VISIBLE(app) ((app)->stab.open ? TAB_COUNT : TAB_SESSION)

/* ---- Config acknowledgements ----
 * Each config packet gets an ack from the drone or remote (relayed by the bridge). Requests are
 * tracked per ack type, one in flight at a time, so an ack can only belong to that request.
 * Unanswered requests are re-sent; later ones for the same device wait their turn. */
struct App;

/* Called once when a tracked request finishes: ok = the device confirmed it applied it.
 * Not ok covers a rejection, no ack after every retry, a failed write, and a disconnect.
 * `user` is the copy of the caller's context given to app_send_then(). */
typedef void (*AckDone)(struct App *app, const void *user, bool ok);
#define ACK_USER_MAX 192

typedef struct {
    uint8_t frame[UART_CONFIG_FRAME_SIZE]; /* the encoded frame, re-sent on a retry */
    size_t len;
    AckDone done;
    uint8_t user[ACK_USER_MAX];
    size_t user_len;
    const char *what; /* for messages, e.g. "Drone config" */
    double timeout;   /* seconds to wait for each attempt's ack */
    int max_attempts, attempts;
} AckRequest;

#define ACK_CHANNELS  3 /* PID gains, drone config, remote config */
#define ACK_QUEUE_CAP 8

typedef struct {
    bool in_flight;
    AckRequest cur;
    double sent_at;
    double quiet_until; /* ignore acks until then: a late duplicate must not count for the next
                           request */
    AckRequest queue[ACK_QUEUE_CAP];
    int qhead, qcount;
} AckChannel;

/* Which device's settings to read back (app_read_config). */
enum {
    CFG_DEVICE_DRONE,
    CFG_DEVICE_REMOTE
};

/* Bits in App.report_mask: which config reports have arrived since the last read request. The
 * first three are in the same order as the PID groups on the PID tab. */
enum {
    REPORT_RATE_PITCH_ROLL = 1 << 0,
    REPORT_RATE_YAW = 1 << 1,
    REPORT_ANGLE_PITCH_ROLL = 1 << 2,
    REPORT_DRONE = 1 << 3,
    REPORT_REMOTE = 1 << 4
};

typedef struct App {
    /* Connection */
    int fd;
    bool connected;
    Telemetry *tel;
    PortInfo ports[UART_MAX_PORTS];
    int nports;
    int port_active, baud_active;
    bool port_edit, baud_edit; /* dropdown lists currently open */

    /* Latest telemetry */
    TelemetryStatus status;
    double last_rx;
    Sample last;
    bool have_last;
    bool live_plots;

    Recorder rec;

    /* Config acks, and the latest result shown in the sidebar */
    AckChannel ack[ACK_CHANNELS];
    char cfg_what[48], cfg_result[80];
    bool cfg_ok;
    double cfg_t;               /* when the result was set; 0 = none */
    uint8_t report_mask;        /* REPORT_* bits received since the last read request */
    bool report_record_only[2]; /* per CFG_DEVICE_*: the pending read is for the recording and
                                    must not touch the fields */

    /* Firmware defaults overlaid with the GUI's saved overrides */
    KVSet pid_defaults, drone_defaults, remote_defaults;

    int main_tab;
    TelemetryTab ttab;
    PidTab ptab;
    DroneTab dtab;
    RemoteTab rtab;
    ConsoleTab ctab;
    SessionTab stab;
} App;

/**
 * @brief Zeroes the application state and initialises every tab.
 *
 * Call once, after the window exists (some tabs create GPU resources). `app` must be heap-allocated
 * because it is large.
 *
 * @param app The application state.
 */
void app_init(App *app);

/**
 * @brief Disconnects and frees what the tabs allocated.
 *
 * @param app The application state.
 */
void app_shutdown(App *app);

/**
 * @brief Per-frame model step, run before drawing.
 *
 * Drains the telemetry thread's queues, advances the config-ack tracker, notices a lost connection
 * and a telemetry timeout, and opens a session file dropped on the window. Safe to call when
 * disconnected.
 *
 * @param app The application state.
 */
void app_update(App *app);

/* ---- Connection ---- */

/**
 * @brief Re-scans for USB serial ports.
 *
 * @param app The application state.
 */
void app_refresh_ports(App *app);

/**
 * @brief Opens the selected port and starts the reader thread.
 *
 * On any failure nothing is left open and the user is told why.
 *
 * @param app The application state.
 */
void app_connect(App *app);

/**
 * @brief Stops the reader thread, closes the port and fails every pending request.
 *
 * Safe to call when already disconnected. The order matters: the reader thread is joined before the
 * descriptor is closed, otherwise it could read from a closed (or reused) descriptor. Any recording
 * is stopped too.
 *
 * @param app The application state.
 */
void app_disconnect(App *app);

/* ---- Messages ---- */

/**
 * @brief Adds a printf-style line to the Console tab, prefixed with the wall-clock time.
 *
 * @param app The application state.
 * @param fmt printf-style format string.
 * @param ... Values for the format string.
 */
void app_log(App *app, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/**
 * @brief Shows a printf-style error in a modal dialog.
 *
 * This does not write to the Console.
 *
 * @param title Dialog title.
 * @param fmt   printf-style format string.
 * @param ...   Values for the format string.
 */
void app_error(const char *title, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/**
 * @brief Checks that a port is open.
 *
 * Shows a "Not Connected" dialog when there is none.
 *
 * @param app The application state.
 * @return true if connected, false otherwise.
 */
bool app_require_connection(App *app);

/* ---- Sending ---- */

/**
 * @brief Frames a payload as a packet and writes it to the bridge.
 *
 * Shows an error dialog and returns false on failure. Config packets are then tracked until the
 * device acknowledges them (or they are retried and reported as unconfirmed); one for a device that
 * is still waiting on an earlier request is queued behind it.
 *
 * @param app     The application state.
 * @param id      Packet id (see enum esp_now_packet_id).
 * @param payload Payload bytes, or NULL for none.
 * @param len     Payload length in bytes.
 * @return true if the packet was sent or queued.
 */
bool app_send(App *app, uint8_t id, const void *payload, size_t len);

/**
 * @brief As app_send(), but calls `done` once when the request finishes.
 *
 * `done` is called with the outcome from app_update() or app_disconnect(), never from inside this
 * call, and `user_len` bytes of `user` are copied for it. Returns false, without calling `done`, if
 * the request could not be started or queued. `done` may itself call app_send_then(), for example
 * to follow an update with a flash save. Internally, untracked packet ids are written straight
 * away; tracked ones become a request that starts now if the device's channel is idle and otherwise
 * joins its queue.
 *
 * @param app      The application state.
 * @param id       Packet id (see enum esp_now_packet_id).
 * @param payload  Payload bytes, or NULL for none.
 * @param len      Payload length in bytes.
 * @param done     Called once with the outcome (true = the device confirmed), or NULL.
 * @param user     Context copied for `done`, or NULL.
 * @param user_len Size of `user` in bytes (at most ACK_USER_MAX).
 * @return true if the request was started or queued.
 */
bool app_send_then(App *app, uint8_t id, const void *payload, size_t len, AckDone done,
                   const void *user, size_t user_len);

/**
 * @brief Merges values into a section of user_defaults.json, and into the live table.
 *
 * The file is re-read first so edits made by anything else are kept. If it exists but cannot be
 * parsed nothing is written, so it is never clobbered. The live table is only updated once the file
 * write succeeded.
 *
 * @param app     The application state.
 * @param section Section of the file ("pid", "drone" or "remote").
 * @param updates Values to store.
 * @param live    The in-memory table to update as well.
 * @return true if the file was written.
 */
bool app_save_defaults(App *app, const char *section, const KVSet *updates, KVSet *live);

/**
 * @brief Asks the drone or remote for the settings it is currently running.
 *
 * The replies are shown straight into that device's tabs as they arrive (see the *_tab_apply_report
 * functions), and a note in the Console says whether all of them made it.
 *
 * @param app    The application state.
 * @param device CFG_DEVICE_DRONE or CFG_DEVICE_REMOTE.
 * @return true if the request was sent or queued.
 */
bool app_read_config(App *app, int device);

/* ---- Session recording ---- */

/**
 * @brief Starts a recording, or stops the one in progress.
 *
 * When a recording starts and the app is connected, the devices' settings are also noted in the
 * file (see app_record_config()).
 *
 * @param app The application state.
 */
void app_toggle_recording(App *app);

/**
 * @brief Stops the recording in progress, if any, and reports where it was saved.
 *
 * @param app The application state.
 */
void app_stop_recording(App *app);

/**
 * @brief Adds an event mark to the recording, shown on the session plots.
 *
 * @param app  The application state.
 * @param text Text of the mark.
 */
void app_record_event(App *app, const char *text);

/**
 * @brief Adds a note to the recording about the settings the devices run (a "# config" line).
 *
 * @param app  The application state.
 * @param text Text of the note.
 */
void app_record_config_line(App *app, const char *text);

/**
 * @brief Asks the drone and remote for their settings and notes them in the recording.
 *
 * Nothing on screen changes. Called when recording starts; does nothing when not connected.
 *
 * @param app The application state.
 */
void app_record_config(App *app);

#endif

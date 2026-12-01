/*
 *****************************************************************************
 * File: tab_remote.c
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Remote config tab: voltage and joystick calibration.
 *****************************************************************************
 */

/*
 * Remote config tab: battery voltage calibration and per-channel joystick calibration
 * (min / centre / max raw ADC readings for throttle, pitch, roll and yaw).
 *
 * Follows the same pattern as tab_drone.c: build a wire struct from the fields, send it with an
 * ack callback, and only treat it as applied (and optionally save to flash / defaults) once the
 * remote has confirmed.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app.h"

enum {
    V_CAL_MULT,
    V_LOW,
    V_CRITICAL
};

static const char *const VOLTAGE_LABELS[3] = {"Voltage cal multiplier", "Low voltage (mV)",
                                              "Critical voltage (mV)"};
static const char *const VOLTAGE_DEFINES[3] = {"VOLTAGE_CAL_MULTIPLIER", "LOW_VOLTAGE",
                                               "CRITICAL_VOLTAGE"};

static const char *const CHANNELS[4] = {"throttle", "pitch", "roll", "yaw"};
static const char *const CHANNEL_TITLES[4] = {"Throttle calibration", "Pitch calibration",
                                              "Roll calibration", "Yaw calibration"};
static const char *const CAL_LABELS[3] = {"Min", "Centre", "Max"};
static const char *const CAL_SUFFIX[3] = {"MIN", "CENTRE", "MAX"};

/**
 * @brief Builds the defaults name of a joystick calibration value.
 *
 * For example "JOYSTICK_THROTTLE_MIN".
 *
 * @param out     Receives the name.
 * @param cap     Size of `out` in bytes.
 * @param channel Channel index (throttle, pitch, roll, yaw).
 * @param which   0 = min, 1 = centre, 2 = max.
 */
static void joystick_define(char *out, size_t cap, int channel, int which)
{
    char up[16];
    size_t i = 0;
    for (; CHANNELS[channel][i] && i + 1 < sizeof(up); i++) {
        up[i] = (char)(CHANNELS[channel][i] - 'a' + 'A');
    }

    up[i] = '\0';
    snprintf(out, cap, "JOYSTICK_%s_%s", up, CAL_SUFFIX[which]);
}

void remote_tab_init(RemoteTab *t, App *app)
{
    memset(t, 0, sizeof(*t));
    t->app = app;
    const KVSet *d = &app->remote_defaults;

    numfield_init(&t->voltage[V_CAL_MULT], kv_get(d, VOLTAGE_DEFINES[V_CAL_MULT], 1.0), 1.0, 0,
                  100000, 3);
    numfield_init(&t->voltage[V_LOW], kv_get(d, VOLTAGE_DEFINES[V_LOW], 0.0), 1.0, 0, 100000, 3);
    numfield_init(&t->voltage[V_CRITICAL], kv_get(d, VOLTAGE_DEFINES[V_CRITICAL], 0.0), 1.0, 0,
                  100000, 3);

    /* A per-channel value falls back to the shared JOYSTICK_CAL_* default
     * until Save to Flash has stored an override for that channel. */
    const double shared[3] = {kv_get(d, "JOYSTICK_CAL_MIN", 0.0),
                              kv_get(d, "JOYSTICK_CAL_CENTRE", 2048.0),
                              kv_get(d, "JOYSTICK_CAL_MAX", 4095.0)};
    for (int c = 0; c < 4; c++) {
        for (int w = 0; w < 3; w++) {
            char key[48];
            joystick_define(key, sizeof(key), c, w);
            numfield_init(&t->joystick[c][w], kv_get(d, key, shared[w]), 1.0, 0, 4095, 0);
        }
    }
}

void remote_tab_apply_report(RemoteTab *t, const struct remote_config_telemetry_t *r, bool show)
{
    /* Always noted in the recording (a "config" line), whatever happens to the fields */
    char note[240];
    snprintf(note, sizeof(note),
             "Remote reports config: voltage_cal=%.3f voltage_low=%u voltage_critical=%u "
             "throttle=%u/%u/%u pitch=%u/%u/%u roll=%u/%u/%u yaw=%u/%u/%u",
             (double)r->voltage_cal_multiplier, r->low_voltage, r->critical_voltage,
             r->throttle.min, r->throttle.centre, r->throttle.max, r->pitch.min, r->pitch.centre,
             r->pitch.max, r->roll.min, r->roll.centre, r->roll.max, r->yaw.min, r->yaw.centre,
             r->yaw.max);
    app_record_config_line(t->app, note);

    if (!show) {
        return;
    }

    const struct joystick_cal_telemetry_t *cal[4] = {&r->throttle, &r->pitch, &r->roll, &r->yaw};

    /* What is on screen is now exactly what the remote has */
    numfield_set(&t->voltage[V_CAL_MULT], (double)r->voltage_cal_multiplier);
    numfield_set(&t->voltage[V_LOW], (double)r->low_voltage);
    numfield_set(&t->voltage[V_CRITICAL], (double)r->critical_voltage);
    for (int c = 0; c < 4; c++) {
        numfield_set(&t->joystick[c][0], (double)cal[c]->min);
        numfield_set(&t->joystick[c][1], (double)cal[c]->centre);
        numfield_set(&t->joystick[c][2], (double)cal[c]->max);
    }

    for (int i = 0; i < 3; i++) {
        t->sent_voltage[i] = t->voltage[i].value;
    }

    for (int c = 0; c < 4; c++) {
        for (int w = 0; w < 3; w++) {
            t->sent_joystick[c][w] = t->joystick[c][w].value;
        }
    }

    t->sent_valid = true;
}

/**
 * @brief Reads the current value of every field.
 *
 * @param t The tab's state.
 * @param v Receives the voltage fields.
 * @param j Receives the joystick fields.
 */
static void snapshot(const RemoteTab *t, double v[3], double j[4][3])
{
    for (int i = 0; i < 3; i++) {
        v[i] = t->voltage[i].value;
    }

    for (int c = 0; c < 4; c++) {
        for (int w = 0; w < 3; w++) {
            j[c][w] = t->joystick[c][w].value;
        }
    }
}

/**
 * @brief Rounds a value to a 16-bit unsigned integer, clamping it to the range.
 *
 * @param v Value to convert.
 * @return The value as a uint16_t.
 */
static uint16_t to_u16(double v)
{
    if (v < 0) {
        return 0;
    }

    if (v > 65535) {
        return 65535;
    }

    return (uint16_t)llround(v);
}

/**
 * @brief Builds a wire-format joystick calibration.
 *
 * @param j Minimum, centre and maximum.
 * @return The calibration.
 */
static struct joystick_cal_telemetry_t cal(const double j[3])
{
    return (struct joystick_cal_telemetry_t){to_u16(j[0]), to_u16(j[1]), to_u16(j[2])};
}

/* What a request hands to its completion callback: a copy, since the fields may have changed
 * by the time the ack arrives. */
typedef struct {
    double v[3];
    double j[4][3];
    bool then_save; /* follow with the flash save once this update is confirmed */
} RemoteSnap;

/**
 * @brief Completion callback for the flash save.
 *
 * Once the remote confirms it has saved, the values are remembered as this GUI's defaults.
 *
 * @param app  The application state.
 * @param user The snapshot passed to app_send_then().
 * @param ok   Whether the device confirmed the request.
 */
static void on_store_done(App *app, const void *user, bool ok)
{
    const RemoteSnap *s = user;
    if (!ok) {
        app_log(app,
                "Remote config: not saved as default (the remote did not confirm the flash save)");
        return;
    }

    /* The remote has it in flash: now remember the values as this GUI's working defaults. */
    KVSet updates = {0};
    for (int i = 0; i < 3; i++) {
        kv_set(&updates, VOLTAGE_DEFINES[i], s->v[i]);
    }

    for (int c = 0; c < 4; c++) {
        for (int w = 0; w < 3; w++) {
            char key[48];
            joystick_define(key, sizeof(key), c, w);
            kv_set(&updates, key, s->j[c][w]);
        }
    }

    if (app_save_defaults(app, "remote", &updates, &app->remote_defaults)) {
        app_log(app, "Saved remote config tab as default");
    } else {
        app_log(app, "Failed to save remote config defaults");
    }
}

/**
 * @brief Asks the remote to persist its config to flash.
 *
 * @param app The application state.
 * @param s   The values being saved.
 * @return true if the request was sent or queued.
 */
static bool send_store(App *app, const RemoteSnap *s)
{
    if (!app_send_then(app, REMOTE_CFG_STORE, NULL, 0, on_store_done, s, sizeof(*s))) {
        return false;
    }

    app_log(app, "-> Sent REMOTE_CFG_STORE (persist to flash)");
    return true;
}

/**
 * @brief Completion callback for a live config update.
 *
 * Only once the remote confirms does the update count as what the remote is running. If a save was
 * requested it follows now.
 *
 * @param app  The application state.
 * @param user The snapshot passed to app_send_then().
 * @param ok   Whether the device confirmed the request.
 */
static void on_config_done(App *app, const void *user, bool ok)
{
    RemoteSnap s =
        *(const RemoteSnap *)user; /* a copy: send_store() below may start another request */
    RemoteTab *t = &app->rtab;

    if (!ok) {
        if (s.then_save) {
            app_log(app, "Remote config: save cancelled, the update was not applied");
        }

        return;
    }

    /* Confirmed: only now is this what the remote is running */
    memcpy(t->sent_voltage, s.v, sizeof(s.v));
    memcpy(t->sent_joystick, s.j, sizeof(s.j));
    t->sent_valid = true;

    if (s.then_save) {
        send_store(app, &s);
    }
}

/**
 * @brief Sends the config live (remote RAM only).
 *
 * It only counts as sent once the remote confirms.
 *
 * @param t         The tab's state.
 * @param then_save true to follow with a flash save once the update is confirmed.
 * @return true if the request was sent or queued.
 */
static bool send_config(RemoteTab *t, bool then_save)
{
    App *app = t->app;
    if (!app_require_connection(app)) {
        return false;
    }

    double v[3], j[4][3];
    snapshot(t, v, j);

    /* A calibration with its min, centre and max out of order would give nonsense readings */
    for (int c = 0; c < 4; c++) {
        if (!(j[c][0] < j[c][1] && j[c][1] < j[c][2])) {
            app_error("Invalid Config",
                      "Joystick %s calibration: min must be below centre, and centre below max.",
                      CHANNELS[c]);
            return false;
        }
    }

    struct remote_config_telemetry_t p = {
        .voltage_cal_multiplier = (float)v[V_CAL_MULT],
        .low_voltage = to_u16(v[V_LOW]),
        .critical_voltage = to_u16(v[V_CRITICAL]),
        .throttle = cal(j[0]),
        .pitch = cal(j[1]),
        .roll = cal(j[2]),
        .yaw = cal(j[3]),
    };
    RemoteSnap snap = {.then_save = then_save};
    memcpy(snap.v, v, sizeof(v));
    memcpy(snap.j, j, sizeof(j));
    if (!app_send_then(app, REMOTE_CFG, &p, sizeof(p), on_config_done, &snap, sizeof(snap))) {
        return false;
    }

    app_log(app, "-> Sent remote config update (live, not yet saved), waiting for confirmation");
    return true;
}

/**
 * @brief Saves the config to the remote's flash.
 *
 * The update goes first if the values changed, the save follows once the remote confirms it, and
 * the values become this GUI's defaults once the save is confirmed.
 *
 * @param t The tab's state.
 */
static void do_save(RemoteTab *t)
{
    App *app = t->app;
    double v[3], j[4][3];
    snapshot(t, v, j);

    bool same = t->sent_valid && memcmp(t->sent_voltage, v, sizeof(v)) == 0 &&
                memcmp(t->sent_joystick, j, sizeof(j)) == 0;
    if (!same) {
        send_config(t, true);
        return;
    }

    RemoteSnap snap = {0};
    memcpy(snap.v, v, sizeof(v));
    memcpy(snap.j, j, sizeof(j));
    send_store(app, &snap);
}

/**
 * @brief Dialog callback: carries out the save if the user chose Yes.
 *
 * @param ctx    The tab state passed to ui_modal_open().
 * @param button Index of the button that was pressed (0 = Yes).
 */
static void on_save_confirmed(void *ctx, int button)
{
    if (button == 0) {
        do_save(ctx);
    }
}

void remote_tab_draw(App *app, Rectangle area)
{
    RemoteTab *t = &app->rtab;

    /* Toolbar: read back what the remote is running */
    ui_text("Shows the values the remote is running now", area.x, area.y + 9, UI_SMALL, UI_MUTED);
    if (ui_btn((Rectangle){area.x + area.width - 170, area.y, 170, UI_BTN_H}, "Read from remote")) {
        app_read_config(app, CFG_DEVICE_REMOTE);
    }

    area.y += UI_BTN_H + UI_GAP;
    area.height -= UI_BTN_H + UI_GAP;

    /* Two rows of three cards: battery + throttle + pitch, info + roll + yaw. */
    float card_h = UI_CARD_HEAD + 3 * UI_ROW_H + UI_PAD;

    Rectangle row0 = {area.x, area.y, area.width, card_h};
    Rectangle row1 = {area.x, area.y + card_h + UI_GAP, area.width, card_h};

    /* Battery */
    Rectangle bat = ui_col(row0, 3, 0, UI_GAP);
    ui_card(bat, "Battery / voltage");
    Rectangle bb = ui_card_body(bat, true);
    for (int i = 0; i < 3; i++) {
        ui_field_row((Rectangle){bb.x, bb.y + (float)i * UI_ROW_H, bb.width, UI_ROW_H},
                     VOLTAGE_LABELS[i], &t->voltage[i]);
    }

    /* Joysticks */
    Rectangle slots[4] = {ui_col(row0, 3, 1, UI_GAP), ui_col(row0, 3, 2, UI_GAP),
                          ui_col(row1, 3, 1, UI_GAP), ui_col(row1, 3, 2, UI_GAP)};
    for (int c = 0; c < 4; c++) {
        ui_card(slots[c], CHANNEL_TITLES[c]);
        Rectangle b = ui_card_body(slots[c], true);
        for (int w = 0; w < 3; w++) {
            ui_field_row((Rectangle){b.x, b.y + (float)w * UI_ROW_H, b.width, UI_ROW_H},
                         CAL_LABELS[w], &t->joystick[c][w]);
        }
    }

    /* Info + actions */
    Rectangle info = ui_col(row1, 3, 0, UI_GAP);
    ui_card(info, "Apply changes");
    Rectangle ib = ui_card_body(info, true);
    ui_text("Send updates the remote's RAM.", ib.x, ib.y + 2, UI_TEXT_SIZE - 1, UI_MUTED);
    ui_text("Save also writes to flash and", ib.x, ib.y + 22, UI_TEXT_SIZE - 1, UI_MUTED);
    ui_text("keeps your local defaults.", ib.x, ib.y + 42, UI_TEXT_SIZE - 1, UI_MUTED);

    float half = (ib.width - 8) / 2;
    float by = ib.y + ib.height - UI_BTN_H - 2;
    if (ui_button((Rectangle){ib.x, by, half, UI_BTN_H}, "Send", UI_ACCENT)) {
        send_config(t, false);
    }

    if (ui_button((Rectangle){ib.x + half + 8, by, half, UI_BTN_H}, "Save", UI_ORANGE) &&
        app_require_connection(app)) {
        ui_modal_open(
            "Save to Flash & Default",
            "Persist the remote's currently-live config to flash, and save these values as "
            "your local working defaults?",
            "Yes;No", on_save_confirmed, t);
    }
}

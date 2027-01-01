/*
 *****************************************************************************
 * File: indicators.c
 * Author: Jack Cairns
 * Date: 28-12-2026
 * Brief: Shows the remote's status on the e-paper screen and the low battery LED.
 *        Other tasks report into one status structure; only this task draws.
 *****************************************************************************
 */

#include "indicators.h"

#include "epd.h"
#include "platform.h"
#include "remote.h"
#include "remote_defaults.h"

#include <driver/gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <stdio.h>

#define INDICATOR_STACK_SIZE (configMINIMAL_STACK_SIZE * 3)
#define INDICATOR_PRIO       (tskIDLE_PRIORITY + 1)

#define TICK_MS          250 // Also half the blink period of the LED
#define TICKS_PER_DRAW   8   // Redraw once every 2 seconds
#define LINK_TIMEOUT_US  4000000
#define NO_PACK_MV       5000 // Below this the drone is not on a flight pack
#define NO_REMOTE_MV     500  // Below this there is no remote battery reading
#define NO_READING_MV    2000 // Below this the drone has no voltage to show
#define ADC_FULL_SCALE   4095.0f
#define ADC_REF_MV       3300.0f
#define VBAT_DIVIDER     2.0f // Two 470k resistors
#define DRONE_FILTER     0.25f
#define REMOTE_FILTER    0.02f
#define SHOWN_STEP_MV    100 // Voltages are shown to 0.1 V
#define SHOWN_DEADBAND   70  // A shown value only moves once the reading is this far from it
#define ALERT_RELEASE_MV 100 // A warning clears once the voltage is this far above it

enum alert_t {
    ALERT_NONE,
    ALERT_LOW,
    ALERT_CRITICAL,
};

struct status_t {
    int64_t lastDroneUs; // 0 until the first packet
    float droneMv;       // Filtered, 0 until the first packet
    float remoteRaw;     // Filtered ADC counts, 0 until the first reading
    enum flight_mode_t flightMode;
    SemaphoreHandle_t mutex;
    uint16_t droneLowMv;
    uint16_t droneCriticalMv;
    uint8_t armed;
    uint8_t emergency;
};

static struct status_t status = {0};

/**
 * @brief Rounds a voltage to the 0.1 V shown on screen, ignoring small wobbles.
 *
 * @param shownMv Value on screen now, 0 if nothing is shown.
 * @param mv      Latest filtered reading.
 * @return The value to show.
 */
static inline uint32_t hold_steady(uint32_t shownMv, float mv)
{
    float difference = mv - (float)shownMv;
    if (shownMv != 0 && difference < SHOWN_DEADBAND && difference > -SHOWN_DEADBAND) {
        return shownMv;
    }

    return ((uint32_t)(mv + SHOWN_STEP_MV / 2.0f) / SHOWN_STEP_MV) * SHOWN_STEP_MV;
}

/**
 * @brief Works out the warning level of one battery, with hysteresis on the way back up.
 *
 * @param current    Level at the last check.
 * @param mv         Battery voltage.
 * @param lowMv      Low warning threshold.
 * @param criticalMv Critical warning threshold.
 * @return The new level.
 */
static inline enum alert_t battery_alert(enum alert_t current, float mv, uint16_t lowMv,
                                         uint16_t criticalMv)
{
    if (mv < criticalMv + ((current == ALERT_CRITICAL) ? ALERT_RELEASE_MV : 0)) {
        return ALERT_CRITICAL;
    }

    if (mv < lowMv + ((current != ALERT_NONE) ? ALERT_RELEASE_MV : 0)) {
        return ALERT_LOW;
    }

    return ALERT_NONE;
}

/**
 * @brief Formats a voltage as five characters, for example "15.2V", or dashes if unknown.
 *
 * @param out  Receives the text.
 * @param size Size of out.
 * @param mv   Voltage, 0 if unknown.
 */
static inline void format_volts(char *out, size_t size, uint32_t mv)
{
    if (mv == 0) {
        snprintf(out, size, "--.-V");
        return;
    }

    snprintf(out, size, "%2lu.%luV", (unsigned long)(mv / 1000), (unsigned long)(mv % 1000 / 100));
}

/**
 * @brief Adds one reading to a running average. The first reading is taken as it is.
 *
 * @param current Average so far, 0 if there have been no readings.
 * @param alpha   Weight of the new reading, from 0 to 1. Smaller is smoother.
 * @param raw     New reading, in the same units as current.
 * @return The new average.
 */
static inline float filter_reading(float current, float alpha, uint16_t raw)
{
    return (current == 0) ? raw : current + alpha * (raw - current);
}

/**
 * @brief Checks whether the drone has been heard recently enough to count as connected.
 *
 * @param last Time of the last POWER packet in microseconds, 0 if none yet.
 * @return 1 if linked, 0 otherwise.
 */
static inline uint8_t is_linked(int64_t last)
{
    return (last != 0) && (esp_timer_get_time() - last < LINK_TIMEOUT_US);
}

/**
 * @brief Converts a reading of the remote's battery sense channel to battery millivolts.
 *
 * @param raw         12-bit ADC reading, which may be an average.
 * @param calibration Correction factor from the remote's config.
 * @return Battery voltage in mV.
 */
static inline float adc_to_mv(float raw, float calibration)
{
    return raw / ADC_FULL_SCALE * ADC_REF_MV * VBAT_DIVIDER * calibration;
}

/**
 * @brief Task that drives the low battery LED and redraws the screen.
 *
 * The LED is on while either battery is low, and blinks while either is critical. Changes of link,
 * arming or flight mode refresh the screen straight away; other changes wait for the driver's
 * next periodic refresh.
 *
 * @param pvParams Unused task argument.
 */
static void indicator_task(void *pvParams)
{
    ARG_UNUSED(pvParams);

    enum alert_t droneAlert = ALERT_NONE;
    enum alert_t remoteAlert = ALERT_NONE;
    uint32_t droneShownMv = 0;
    uint32_t remoteShownMv = 0;
    float lowestMv = 0;
    uint32_t flightMs = 0;
    uint32_t tick = 0;
    uint8_t lastEvents = 0xFF; // Forces a refresh on the first draw
    uint8_t ledOn = 0;
    TickType_t wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TICK_MS));

        // Snapshot the current state and config
        struct nvs_remote_cfg_t cfg;
        remote_config_snapshot(&cfg);
        xSemaphoreTake(status.mutex, portMAX_DELAY);
        struct status_t now = status;
        xSemaphoreGive(status.mutex);

        // Is the drone linked and possibly on USB power?
        uint8_t linked = is_linked(now.lastDroneUs);
        uint8_t droneValid = linked && (now.droneMv > NO_PACK_MV);
        float droneMv = now.droneMv;
        float remoteMv = adc_to_mv(now.remoteRaw, cfg.voltage_cal_multiplier);
        uint8_t remoteValid = remoteMv > NO_REMOTE_MV;

        // Set the alerts for drone and remote
        droneAlert = droneValid
                         ? battery_alert(droneAlert, droneMv, now.droneLowMv, now.droneCriticalMv)
                         : ALERT_NONE;
        remoteAlert = remoteValid ? battery_alert(remoteAlert, remoteMv, cfg.low_voltage,
                                                  cfg.critical_voltage)
                                  : ALERT_NONE;

        if (droneAlert == ALERT_CRITICAL || remoteAlert == ALERT_CRITICAL) {
            ledOn = !ledOn;
        } else {
            ledOn = (droneAlert == ALERT_LOW || remoteAlert == ALERT_LOW);
        }

        gpio_set_level(PIN_LOW_BAT_LED, ledOn);

        if (now.armed && !now.emergency) {
            flightMs += TICK_MS;
        }

        if (droneValid && (lowestMv == 0 || droneMv < lowestMv)) {
            lowestMv = droneMv;
        }

        uint8_t events =
            linked | (now.armed << 1) | (now.emergency << 2) | ((now.flightMode == STABILISE) << 3);
        uint8_t changed = (events != lastEvents);
        if (!changed && (++tick % TICKS_PER_DRAW) != 0) {
            continue;
        }

        lastEvents = events;
        // Any battery is shown, but only a flight pack gets warnings and a volts per cell figure
        uint8_t dronePresent = linked && (now.droneMv > NO_READING_MV);
        droneShownMv = dronePresent ? hold_steady(droneShownMv, droneMv) : 0;
        remoteShownMv = remoteValid ? hold_steady(remoteShownMv, remoteMv) : 0;

        char line[EPD_COLS + 1];
        char volts[8];
        char other[8];

        epd_draw_link_icon(0, 0, linked);
        epd_draw_text(4, 1, linked ? "CONNECTED" : "NO LINK  ", 0);
        // Padded to a fixed width rather than cleared first: clearing would mark the screen
        // changed on every draw, and it would refresh even when nothing had moved
        // E-STOP is a black box with a one cell border. Otherwise the same cells are drawn white
        for (uint8_t row = 0; row <= 2; row += 2) {
            epd_draw_text(31, row, "        ", now.emergency);
        }

        if (now.emergency) {
            epd_draw_text(31, 1, " E-STOP ", 1);
            epd_draw_text(39, 1, " ", 0);
        } else {
            epd_draw_text(31, 1, now.armed ? " ARMED   " : " DISARMED", 0);
        }

        snprintf(line, sizeof(line), "MODE    %s",
                 (now.flightMode == STABILISE) ? "STABILISE" : "ACRO     ");
        epd_draw_text(0, 4, line, 0);

        format_volts(volts, sizeof(volts), droneShownMv);
        uint32_t cellMv =
            (droneValid && droneShownMv) ? droneShownMv / DRONE_BATTERY_CELLS + SHOWN_STEP_MV / 2 : 0;
        format_volts(other, sizeof(other), cellMv);
        snprintf(line, sizeof(line), "DRONE   %s     %s/cell", volts, other);
        epd_draw_text(0, 6, line, 0);

        format_volts(volts, sizeof(volts), remoteShownMv);
        snprintf(line, sizeof(line), "REMOTE  %s", volts);
        epd_draw_text(0, 8, line, 0);

        format_volts(volts, sizeof(volts), hold_steady(0, lowestMv));
        snprintf(line, sizeof(line), "FLIGHT  %02lu min     LOWEST %s",
                 (unsigned long)(flightMs / 60000), volts);
        epd_draw_text(0, 11, line, 0);

        if (changed) {
            epd_request_refresh();
        }
    }
}

esp_err_t indicators_init(void)
{
    status.mutex = xSemaphoreCreateMutex();
    if (status.mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    gpio_config_t led = {.mode = GPIO_MODE_OUTPUT, .pin_bit_mask = (1ULL << PIN_LOW_BAT_LED)};
    esp_err_t err = gpio_config(&led);
    if (err != ESP_OK) {
        return err;
    }
    gpio_set_level(PIN_LOW_BAT_LED, 0);

    BaseType_t result =
        xTaskCreate(indicator_task, "INDICATORS", INDICATOR_STACK_SIZE, NULL, INDICATOR_PRIO, NULL);
    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

void indicators_set_state(uint8_t armed, uint8_t emergency, enum flight_mode_t flightMode)
{
    xSemaphoreTake(status.mutex, portMAX_DELAY);
    status.armed = armed;
    status.emergency = emergency;
    status.flightMode = flightMode;
    xSemaphoreGive(status.mutex);
}

void indicators_set_remote_battery(uint16_t raw)
{
    xSemaphoreTake(status.mutex, portMAX_DELAY);
    status.remoteRaw = filter_reading(status.remoteRaw, REMOTE_FILTER, raw);
    xSemaphoreGive(status.mutex);
}

void indicators_set_drone_power(const struct power_data_telemetry_t *power)
{
    xSemaphoreTake(status.mutex, portMAX_DELAY);
    status.droneMv = filter_reading(status.droneMv, DRONE_FILTER, power->battery);
    status.droneLowMv = power->low_voltage;
    status.droneCriticalMv = power->critical_voltage;
    status.lastDroneUs = esp_timer_get_time();
    xSemaphoreGive(status.mutex);
}

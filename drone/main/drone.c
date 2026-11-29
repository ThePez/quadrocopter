/*
 *****************************************************************************
 * File: drone.c
 * Author: Jack Cairns
 * Date: 27-06-2025
 * Brief: Drone setup and state: failsafes, battery sensing, telemetry, config updates.
 *****************************************************************************
 */

#include "drone.h"

#include "common_functions.h"
#include "drone_defaults.h"
#include "espnow_comm.h"
#include "imu.h"
#include "input_task.h"
#include "motors.h"
#include "pid_defaults.h"
#include "pid_task.h"

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <nvs_flash.h>

#define TAG "DRONE"

#define BATTERY_ADC_CHANNEL ADC_CHANNEL_7

// 50 Hz - fast enough to see oscillations on the config-app plots
#define TELEMETRY_PERIOD_US 20000

// Low-battery alerts to the remote are blocked if it hasn't been heard from for this long
#define REMOTE_ALERT_TIMEOUT_US 10000000 // 10 seconds

// Not a multiple of TELEMETRY_PERIOD_US
#define BATTERY_PERIOD_US 1010000

////////////////////////////// Global Variables //////////////////////////////

struct drone_config_t droneData = {.mode = ACRO};
// The live drone config (also what is saved to flash). Private: other files go through
// drone_config_snapshot() / drone_config_set_pid(), which take cfgMutex.
static struct nvs_drone_cfg_t droneCfg;

// Default drone config
static struct nvs_drone_cfg_t droneDefaults = {
    .version = NVS_DRONE_CFG_VERSION,
    .rate_pitch_roll = {.kp = RATE_PITCH_ROLL_KP,
                        .ki = RATE_PITCH_ROLL_KI,
                        .kd = RATE_PITCH_ROLL_KD,
                        .dtermAlpha = RATE_PITCH_ROLL_KD_ALPHA},
    .rate_yaw = {.kp = RATE_YAW_KP,
                 .ki = RATE_YAW_KI,
                 .kd = RATE_YAW_KD,
                 .dtermAlpha = RATE_YAW_KD_ALPHA},
    .angle_pitch_roll = {.kp = ANGLE_PITCH_ROLL_KP,
                         .ki = ANGLE_PITCH_ROLL_KI,
                         .kd = ANGLE_PITCH_ROLL_KD,
                         .dtermAlpha = ANGLE_PITCH_ROLL_KD_ALPHA},
    .max_rate = MAX_RATE,
    .max_angle = MAX_ANGLE,
    .fail_angle = FAIL_ANGLE,
    .min_throttle = MIN_THROTTLE,
    .max_throttle = MAX_THROTTLE,
    .coms_timeout_us = FAILSAFE_TIMEOUT_US,
    .low_voltage = LOW_VOLTAGE,
    .critical_voltage = CRITICAL_VOLTAGE,
    .gyro_alpha = GYRO_FILTER_ALPHA};

// ADC
static adc_oneshot_unit_handle_t adcHandle;
static adc_cali_handle_t adcCaliHandle;

//////////////////////////////////////////////////////////////////////////////

/* Setup Functions */

// Sets up ADC calibration for the battery channel.
static esp_err_t adc_calibration_init(void)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    uint8_t calibrated = 0;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = ADC_UNIT_1,
            .chan = BATTERY_ADC_CHANNEL,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = 1;
        }
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is \"Line Fitting\"");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = ADC_UNIT_1,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };

        ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = 1;
        }
    }
#endif

    adcCaliHandle = handle;
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Calibration Success");
        return ESP_OK;
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
        ESP_LOGW(TAG, "eFuse not burnt, skip software calibration");
    } else {
        ESP_LOGE(TAG, "Invalid arg or no memory");
    }

    return ESP_ERR_NOT_SUPPORTED;
}

// Configures the oneshot ADC unit/channel used for battery voltage sensing.
static esp_err_t adc_init(void)
{

    adc_oneshot_unit_init_cfg_t unitConfig = {.unit_id = ADC_UNIT_1};
    CHECK_ERR(adc_oneshot_new_unit(&unitConfig, &adcHandle), "ADC new unit failed");

    adc_oneshot_chan_cfg_t config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };

    CHECK_ERR(adc_oneshot_config_channel(adcHandle, BATTERY_ADC_CHANNEL, &config),
              "ADC channel config failed");

    esp_err_t err = adc_calibration_init();
    if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) {
        return err;
    }

    return ESP_OK;
}

// Creates and starts a periodic esp_timer that invokes cb every periodUS microseconds.
static void timer_task_callback_init(int periodUS, void (*callback)(void *))
{

    esp_timer_create_args_t config = {
        .callback = callback,              // Function to execute
        .dispatch_method = ESP_TIMER_TASK, // Where the function is called from
        .arg = NULL                        // Input argument
    };

    esp_timer_handle_t timerHandle = NULL;
    esp_timer_create(&config, &timerHandle);
    esp_timer_start_periodic(timerHandle, periodUS);
}

/* Functions run in the ESP-TIMER-TASK */

// TimerTask Callback: Periodically reads and stores the battery voltage
static void battery_callback(void *args)
{
    ARG_UNUSED(args);

    int raw_value;
    esp_err_t ret = adc_oneshot_read(adcHandle, BATTERY_ADC_CHANNEL, &raw_value);

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ADC read failed");
        return;
    }

    float battery_voltage;

    if (adcCaliHandle != NULL) {
        // Use calibrated reading
        int calibrated_voltage;
        adc_cali_raw_to_voltage(adcCaliHandle, raw_value, &calibrated_voltage);
        battery_voltage = (float)calibrated_voltage * VOLTAGE_MULTIPLIER;
    } else {
        // Fallback to uncalibrated (0-3.3V range for 12dB attenuation)
        battery_voltage = (float)raw_value * NON_CALIBRATED_MULTIPLIER * VOLTAGE_MULTIPLIER;
    }

    // Store as millivolts
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    droneData.battery = (uint16_t)battery_voltage; // mV
    int64_t lastRemoteTime = droneData.lastRemoteTime;
    xSemaphoreGive(droneData.mutex);

    // If battery volatage is too low -> send a signal to the remote
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    uint16_t lowVoltage = droneCfg.low_voltage;
    xSemaphoreGive(cfgMutex);

    // Only worth alerting if the remote is there to hear it. A send to a remote that
    // is off is never acknowledged, and the radio retries it for ~50 ms, holding
    // the send slot that telemetry needs. (lastRemoteTime is 0 until first contact.)
    uint8_t remoteHeard =
        (lastRemoteTime != 0) && (esp_timer_get_time() - lastRemoteTime < REMOTE_ALERT_TIMEOUT_US);

    if (battery_voltage < lowVoltage && remoteHeard) {
        struct wifi_packet_t packet = {.packet_id = POWER};
        packet.data.power.battery = battery_voltage;

        static uint32_t attempts = 0;
        static uint32_t skipped = 0;
        static uint32_t missedInARow = 0;
        const uint32_t REPORT_EVERY = 30;
        const uint32_t FORCE_AFTER = 30;

        attempts++;

        // Normally only send if the previous message has finished. If every
        // attempt for FORCE_AFTER seconds was skipped, the alert must get
        // through: wait briefly for the slot, then send regardless.
        uint8_t force = (missedInARow >= FORCE_AFTER);
        uint8_t haveSlot =
            (xSemaphoreTake(wifiSendSemaphore, force ? pdMS_TO_TICKS(100) : 0) == pdTRUE);

        if (haveSlot || force) {
            if (force) {
                ESP_LOGW(TAG, "Low battery alert: forcing send after %lu skipped attempts",
                         (unsigned long)missedInARow);
            }

            esp_err_t result = esp_now_send_packet(remote_mac, &packet);
            if (result != ESP_OK) {
                ESP_LOGW(TAG, "Power callback send failed: %s", esp_err_to_name(result));
                if (haveSlot) {
                    xSemaphoreGive(wifiSendSemaphore);
                }
            }

            missedInARow = 0;
        } else {
            skipped++;
            missedInARow++;
        }

        if (attempts >= REPORT_EVERY) {
            if (skipped > 0) {
                ESP_LOGW(TAG,
                         "Low battery alert: skipped %lu of %lu sends (previous send not finished)",
                         (unsigned long)skipped, (unsigned long)attempts);
            }
            attempts = 0;
            skipped = 0;
        }
    }
}

// TimerTask Callback: Periodically sends bridge a snapshot of the drone's state
static void system_data_callback(void *args)
{
    ARG_UNUSED(args);

    struct wifi_packet_t packet = {.packet_id = SENSOR};
    struct sensor_telemetry_t *telemetry = &packet.data.sensor;

    struct pid_snapshot_t state;
    pid_task_get_snapshot(&state);

    telemetry->pitch_angle = state.attitude.pitchAngle;
    telemetry->roll_angle = state.attitude.rollAngle;
    telemetry->yaw_angle = state.attitude.yawAngle;
    telemetry->pitch_rate = state.attitude.pitchRate;
    telemetry->roll_rate = state.attitude.rollRate;
    telemetry->yaw_rate = state.attitude.yawRate;
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    telemetry->mode = droneData.mode;
    telemetry->battery = droneData.battery;
    xSemaphoreGive(droneData.mutex);
    telemetry->pid_pitch = state.pid.pitch_pid;
    telemetry->pid_roll = state.pid.roll_pid;
    telemetry->pid_yaw = state.pid.yaw_pid;
    telemetry->motor_a = state.motors.motorA;
    telemetry->motor_b = state.motors.motorB;
    telemetry->motor_c = state.motors.motorC;
    telemetry->motor_d = state.motors.motorD;
    telemetry->loop_dt_max_us = pid_task_take_loop_dt_max_us();
    struct target_parameters_t cmd;
    input_task_get_command(&cmd);
    telemetry->cmd_pitch = cmd.pitch;
    telemetry->cmd_roll = cmd.roll;
    telemetry->cmd_yaw = cmd.yaw;
    telemetry->cmd_throttle = (uint16_t)cmd.throttle;

    // Only allow sending after the previous message was sent.
    static uint32_t attempts = 0;
    static uint32_t skipped = 0;
    static int64_t lastReportUs = 0;

    attempts++;
    if (xSemaphoreTake(wifiSendSemaphore, 0) == pdTRUE) {
        esp_err_t result = esp_now_send_packet(bridge_mac, &packet);
        if (result != ESP_OK) {
            ESP_LOGW(TAG, "data callback send failed: %s", esp_err_to_name(result));
            xSemaphoreGive(wifiSendSemaphore);
        }
    } else {
        skipped++;
    }

    int64_t now = esp_timer_get_time();
    if (now - lastReportUs >= 5000000) {
        if (skipped > 0) {
            ESP_LOGW(TAG, "Telemetry: skipped %lu of %lu packets (previous send not finished)",
                     (unsigned long)skipped, (unsigned long)attempts);
        }
        attempts = 0;
        skipped = 0;
        lastReportUs = now;
    }
}

// Logs the currently loaded droneCfg.
static void print_config(void)
{
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    struct nvs_drone_cfg_t cfg = droneCfg;
    xSemaphoreGive(cfgMutex);

    ESP_LOGI(TAG, "==== Drone Config (v%u) ====", cfg.version);
    ESP_LOGI(TAG, "== PID Gains ==");
    ESP_LOGI(TAG, "Rate PID (pitch/roll):  kp=%.4f ki=%.4f kd=%.4f dtermAlpha=%.4f",
             cfg.rate_pitch_roll.kp, cfg.rate_pitch_roll.ki, cfg.rate_pitch_roll.kd,
             cfg.rate_pitch_roll.dtermAlpha);
    ESP_LOGI(TAG, "Rate PID (yaw):         kp=%.4f ki=%.4f kd=%.4f dtermAlpha=%.4f",
             cfg.rate_yaw.kp, cfg.rate_yaw.ki, cfg.rate_yaw.kd, cfg.rate_yaw.dtermAlpha);
    ESP_LOGI(TAG, "Angle PID (pitch/roll): kp=%.4f ki=%.4f kd=%.4f dtermAlpha=%.4f",
             cfg.angle_pitch_roll.kp, cfg.angle_pitch_roll.ki, cfg.angle_pitch_roll.kd,
             cfg.angle_pitch_roll.dtermAlpha);
    ESP_LOGI(TAG, "== Remote mappings ==");
    ESP_LOGI(TAG, "Max rate: %.2f deg/s   Max angle: %.2f deg   Fail angle: %.2f deg", cfg.max_rate,
             cfg.max_angle, cfg.fail_angle);
    ESP_LOGI(TAG, "Throttle range: %.2f - %.2f", cfg.min_throttle, cfg.max_throttle);
    ESP_LOGI(TAG, "Gyro filter alpha: %.2f", cfg.gyro_alpha);
    ESP_LOGI(TAG, "== Saftey ==");
    ESP_LOGI(TAG, "Coms timeout: %lld ms", cfg.coms_timeout_us / 1000);
    ESP_LOGI(TAG, "Battery: low=%u mV critical=%u mV", cfg.low_voltage, cfg.critical_voltage);
}

/* Initialisation and public functions */

esp_err_t init_drone(void)
{

    CHECK_ERR(nvs_init(), "NVS init failed");

    // Load configuration data from flash memory
    esp_err_t err = device_config_load("droneCfg", &droneCfg, sizeof(struct nvs_drone_cfg_t),
                                       NVS_DRONE_CFG_VERSION, &droneDefaults);
    if (err == ESP_ERR_NVS_TYPE_MISMATCH) {
        // Either first boot or struct update has occured
        droneCfg = droneDefaults;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to load drone config from flash");
        esp_restart(); // This function doesn't return
    }

    // Display loaded config
    print_config();

    // ADC for measuring the battery voltage
    CHECK_ERR_NO_LOG(adc_init());

    // Start the imu setup task
    CHECK_ERR(imu_init(), "IMU init failed");

    // Wait for the IMU initialisation to finish
    vTaskDelay(pdMS_TO_TICKS(50));

    // Setup ESP-NOW (pair the bridge and remote)
    const uint8_t *macs[] = {remote_mac, bridge_mac};
    CHECK_ERR_NO_LOG(esp_now_module_init(macs, 2));

    // Wait to ensure the wifiQueue is created before timer callback tasks are registered
    while (!wifiQueue) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // Setup PWM - motors off until the flight loop takes over
    CHECK_ERR_NO_LOG(esc_pwm_init(MOTOR_SPEED_MIN));

    // Mutex protecting droneData - must exist before task startup
    droneData.mutex = xSemaphoreCreateMutex();
    if (droneData.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create droneData mutex");
        return ESP_FAIL;
    }

    // Initialise a callback for returning info back to the PC app
    timer_task_callback_init(TELEMETRY_PERIOD_US, system_data_callback);

    // Initialise a callback for checking battery voltage
    // Roughly once a second. Deliberately NOT exactly 1 s: that is a whole number of
    // telemetry periods, so both callbacks would fire together every time and the
    // telemetry send (which runs first) would always hold the send slot.
    timer_task_callback_init(BATTERY_PERIOD_US, battery_callback);

    // Create the 2 control Tasks
    CHECK_ERR(input_task_init(), "Input task init failed");
    CHECK_ERR(pid_task_init(), "PID task init failed");

    return ESP_OK;
}

// Range-checks a DRONE_CFG update before it is applied. Written as !(x >= lo) style so
// a NaN fails every check. Logs the first field that is out of range.
static uint8_t drone_config_valid(const struct drone_config_telemetry_t *p)
{
    if (!(p->min_throttle >= MOTOR_SPEED_MIN && p->min_throttle <= 1500.0f)) {
        ESP_LOGE(TAG, "Config rejected: min_throttle %.0f not in 1000-1500", p->min_throttle);
        return 0;
    }

    if (!(p->max_throttle >= p->min_throttle + 200.0f && p->max_throttle <= MOTOR_SPEED_MAX)) {
        ESP_LOGE(TAG, "Config rejected: max_throttle %.0f must be 200+ above min and <= 2000",
                 p->max_throttle);
        return 0;
    }

    if (!(p->max_rate > 0.0f && p->max_rate <= 1000.0f)) {
        ESP_LOGE(TAG, "Config rejected: max_rate %.1f not in 0-1000", p->max_rate);
        return 0;
    }

    if (!(p->max_angle > 0.0f && p->max_angle <= 45.0f)) {
        ESP_LOGE(TAG, "Config rejected: max_angle %.1f not in 0-45", p->max_angle);
        return 0;
    }

    if (!(p->fail_angle > p->max_angle && p->fail_angle <= 80.0f)) {
        ESP_LOGE(TAG, "Config rejected: fail_angle %.1f must be above max_angle and <= 80",
                 p->fail_angle);
        return 0;
    }

    if (!(p->gyro_alpha >= 0.05f && p->gyro_alpha <= 1.0f)) {
        ESP_LOGE(TAG, "Config rejected: gyro_alpha %.3f not in 0.05-1", p->gyro_alpha);
        return 0;
    }

    if (p->coms_timeout_us < 100000 || p->coms_timeout_us > 10000000) {
        ESP_LOGE(TAG, "Config rejected: coms_timeout %lu us not in 0.1-10 s",
                 (unsigned long)p->coms_timeout_us);
        return 0;
    }

    if (p->critical_voltage > p->low_voltage) {
        ESP_LOGE(TAG, "Config rejected: critical voltage %u mV is above low voltage %u mV",
                 p->critical_voltage, p->low_voltage);
        return 0;
    }

    return 1;
}

esp_err_t drone_config_handle_update(struct drone_config_telemetry_t *packet)
{
    if (!drone_config_valid(packet)) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    droneCfg.max_rate = packet->max_rate;
    droneCfg.max_angle = packet->max_angle;
    droneCfg.fail_angle = packet->fail_angle;
    droneCfg.min_throttle = packet->min_throttle;
    droneCfg.max_throttle = packet->max_throttle;
    droneCfg.coms_timeout_us = packet->coms_timeout_us;
    droneCfg.low_voltage = packet->low_voltage;
    droneCfg.critical_voltage = packet->critical_voltage;
    droneCfg.gyro_alpha = packet->gyro_alpha;
    xSemaphoreGive(cfgMutex);

    // The PID task flies from its own copy of the config
    pid_task_config_changed();

    ESP_LOGI(TAG, "Drone config updated live (not yet saved to flash)");
    return ESP_OK;
}

void drone_config_set_pid(const struct pid_config_telemetry_t *packet, float dAlpha)
{
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    struct nvs_pid_cfg_t *gains;
    if (packet->mode) {
        gains = &droneCfg.angle_pitch_roll;
    } else {
        gains = (packet->axis == 1) ? &droneCfg.rate_yaw : &droneCfg.rate_pitch_roll;
    }

    gains->kp = packet->kp;
    gains->ki = packet->ki;
    gains->kd = packet->kd;
    gains->dtermAlpha = dAlpha;
    xSemaphoreGive(cfgMutex);
}

void drone_config_snapshot(struct nvs_drone_cfg_t *out)
{
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    *out = droneCfg;
    xSemaphoreGive(cfgMutex);
}

esp_err_t drone_config_handle_save(void)
{
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    struct nvs_drone_cfg_t snapshot = droneCfg;
    xSemaphoreGive(cfgMutex);
    CHECK_ERR(device_config_save("droneCfg", &snapshot, sizeof(struct nvs_drone_cfg_t)),
              "Failed to update cfg to NVS");
    return ESP_OK;
}

/* ESC programming mode - bypasses flight control entirely so the throttle
 * channel drives all 4 ESCs directly, allowing entry to the ESC's own
 * programming menu (which requires seeing max throttle on power-up). */

static void esc_program_task(void *pvParams)
{
    ARG_UNUSED(pvParams);

    while (1) {
        xSemaphoreTake(droneData.mutex, portMAX_DELAY);
        int64_t lastRemoteTime = droneData.lastRemoteTime;
        xSemaphoreGive(droneData.mutex);

        // Leave the startup duty cycle untouched until the remote actually
        // connects - otherwise the command's zeroed default would
        // immediately stomp the max-throttle signal the ESCs need to see.
        if (lastRemoteTime != 0) {
            struct target_parameters_t cmd;
            input_task_get_command(&cmd);
            uint16_t duty = (uint16_t)cmd.throttle;
            for (uint8_t i = 0; i < NUMBER_OF_MOTORS; i++) {
                esc_pwm_set_duty_cycle((MotorIndex)i, duty);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t init_esc_programming(void)
{

    // Motors up at max throttle immediately - most ESCs enter their
    // programming menu by seeing max throttle as the first signal on power-up
    CHECK_ERR_NO_LOG(esc_pwm_init(MOTOR_SPEED_MAX));

    // Only the remote is needed for this
    const uint8_t *macs[] = {remote_mac};
    CHECK_ERR_NO_LOG(esp_now_module_init(macs, 1));

    while (!wifiQueue) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    droneData.mutex = xSemaphoreCreateMutex();
    if (droneData.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create droneData mutex");
        return ESP_FAIL;
    }

    // Reuse the input task to keep the pilot's command updated from REMOTE packets
    CHECK_ERR(input_task_init(), "Input task init failed");

    BaseType_t result = xTaskCreate(esc_program_task, "ESC_PROGRAM_TASK",
                                    configMINIMAL_STACK_SIZE * 2, NULL, tskIDLE_PRIORITY + 2, NULL);
    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

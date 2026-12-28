/*
 *****************************************************************************
 * File: drone.c
 * Author: Jack Cairns
 * Date: 27-06-2025
 * Brief: Drone setup and state: failsafes, battery sensing, telemetry, config updates.
 *****************************************************************************
 */

#include "drone.h"
#include "platform.h"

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

#define TELEMETRY_PERIOD_US     20000    // 50 Hz
#define REMOTE_ALERT_TIMEOUT_US 10000000 // 10 seconds
#define BATTERY_PERIOD_US       1010000  // slightly offset from TELEMETRY_PERIOD
#define FORCE_AFTER             30       // Force a battery status send after this many skiped
#define MIN_DTERM_ALPHA         0.01f
#define MAX_PID_GAIN            100.0f // largest Kp, Ki or Kd accepted from the ground station

////////////////////////////// Global Variables //////////////////////////////

// Active State of the drone
struct drone_state_t droneState = {.mode = ACRO};

//////////////////////////// File Global Variables ///////////////////////////

// Current Snapshot of the hardware configuration
static struct nvs_drone_cfg_t droneCfg;
static SemaphoreHandle_t droneCfgMutex = NULL;

// ESC signal pins for this board
static const struct motor_pins_t motorPins = {
    .gpio = {PIN_MOTOR_A, PIN_MOTOR_B, PIN_MOTOR_C, PIN_MOTOR_D}};

// IMU wiring for this board
static const struct imu_pins_t imuPins = {.host = BOARD_SPI_HOST,
                                          .mosi = PIN_SPI_MOSI,
                                          .miso = PIN_SPI_MISO,
                                          .sclk = PIN_SPI_CLK,
                                          .cs = PIN_IMU_CS,
                                          .intr = PIN_IMU_INT,
                                          .rst = PIN_IMU_RST};

// Default drone config
static const struct nvs_drone_cfg_t droneDefaults = {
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

/**
 * @brief Sets up ADC calibration for the battery channel.
 *
 * Tries the curve-fitting scheme, then line-fitting, whichever the chip supports. The result is
 * stored in adcCaliHandle; if it stays NULL, battery_callback() falls back to the uncalibrated
 * conversion.
 *
 * @param unit    ADC unit of the battery sense pin.
 * @param channel ADC channel of the battery sense pin.
 * @return ESP_OK if a calibration scheme was created, otherwise ESP_ERR_NOT_SUPPORTED.
 */
static esp_err_t adc_calibration_init(adc_unit_t unit, adc_channel_t channel)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    uint8_t calibrated = 0;
    

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is \"Curve Fitting\"");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .chan = channel,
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
    ARG_UNUSED(channel); // Only the curve-fitting scheme needs it
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is \"Line Fitting\"");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = unit,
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

/**
 * @brief Configures the one-shot ADC unit and channel used to sense the battery voltage.
 *
 * Calibration is optional: a chip without it is still accepted.
 *
 * @param unit    ADC unit of the battery sense pin.
 * @param channel ADC channel of the battery sense pin.
 * @return ESP_OK on success, or an error code if the unit or channel could not be set up.
 */
static esp_err_t adc_init(adc_unit_t unit, adc_channel_t channel)
{

    adc_oneshot_unit_init_cfg_t unitConfig = {.unit_id = unit};
    CHECK_ERR(adc_oneshot_new_unit(&unitConfig, &adcHandle), "ADC new unit failed");

    adc_oneshot_chan_cfg_t config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };

    CHECK_ERR(adc_oneshot_config_channel(adcHandle, channel, &config),
              "ADC channel config failed");

    esp_err_t err = adc_calibration_init(unit, channel);
    if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) {
        return err;
    }

    return ESP_OK;
}

/**
 * @brief Creates and starts a periodic timer that calls `callback` from the esp_timer task.
 *
 * @param periodUS Period in microseconds.
 * @param callback Function to call every period.
 */
static void timer_task_callback_init(int periodUS, esp_timer_cb_t callback)
{

    esp_timer_create_args_t config = {
        .callback = callback,              // Function to execute
        .dispatch_method = ESP_TIMER_TASK, // Where the function is called from
        .arg = NULL                        // Input argument
    };

    esp_timer_handle_t timerHandle = NULL;
    if (esp_timer_create(&config, &timerHandle)) {
        ESP_LOGE(TAG, "Time create failed");
        return;
    }

    if (esp_timer_start_periodic(timerHandle, periodUS)) {
        ESP_LOGE(TAG, "Timer start failed");
    }
}

/************************ Functions run in the ESP-TIMER-TASK ************************************/

/**
 * @brief Timer callback that reads the battery voltage and stores it in droneState.
 *
 * Uses the calibrated reading when available. If the voltage is below the configured low-battery
 * threshold and the remote has been heard recently, it also queues a low-battery alert for the
 * remote (skipped if the previous send has not finished).
 *
 * @param args Unused timer argument.
 */
static void battery_callback(void *args)
{
    ARG_UNUSED(args);

    int raw_value;
    esp_err_t ret = adc_oneshot_read(adcHandle, BOARD_VBAT_ADC_CHANNEL, &raw_value);

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ADC read failed");
        return;
    }

    float battery_voltage;

    if (adcCaliHandle != NULL) {
        // Use calibrated reading
        int calibrated_voltage;
        adc_cali_raw_to_voltage(adcCaliHandle, raw_value, &calibrated_voltage);
        battery_voltage = (float)calibrated_voltage;
    } else {
        // Fallback to uncalibrated (0-3.3V range for 12dB attenuation)
        battery_voltage = (float)raw_value * NON_CALIBRATED_MULTIPLIER;
    }

    // Store as millivolts
    battery_voltage *= VOLTAGE_MULTIPLIER;
    xSemaphoreTake(droneState.mutex, portMAX_DELAY);
    droneState.battery = (uint16_t)battery_voltage; // mV
    int64_t lastRemoteTime = droneState.lastRemoteTime;
    xSemaphoreGive(droneState.mutex);

    // If battery volatage is too low -> send a signal to the remote
    xSemaphoreTake(droneCfgMutex, portMAX_DELAY);
    uint16_t lowVoltage = droneCfg.low_voltage;
    xSemaphoreGive(droneCfgMutex);

    uint8_t remoteHeard =
        (lastRemoteTime != 0) && (esp_timer_get_time() - lastRemoteTime < REMOTE_ALERT_TIMEOUT_US);

    if (battery_voltage < lowVoltage && remoteHeard) {
        struct wifi_packet_t packet = {.packet_id = POWER};
        packet.data.power.battery = battery_voltage;
        static uint32_t missedInARow = 0;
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
            missedInARow++;
        }
    }
}

/**
 * @brief Timer callback that sends the bridge a telemetry packet describing the drone's state.
 *
 * Gathers the PID task's snapshot, the flight mode and battery, and the pilot's command, and sends
 * it only if the previous packet has finished sending.
 *
 * @param args Unused timer argument.
 */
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
    xSemaphoreTake(droneState.mutex, portMAX_DELAY);
    telemetry->mode = droneState.mode;
    telemetry->battery = droneState.battery;
    xSemaphoreGive(droneState.mutex);
    telemetry->pid_pitch = state.pid.pitch_pid;
    telemetry->pid_roll = state.pid.roll_pid;
    telemetry->pid_yaw = state.pid.yaw_pid;
    telemetry->motor_a = state.motors.motorA;
    telemetry->motor_b = state.motors.motorB;
    telemetry->motor_c = state.motors.motorC;
    telemetry->motor_d = state.motors.motorD;
    telemetry->loop_dt_max_us = pid_task_take_loop_dt_max_us();
    struct target_parameters_t cmd;
    input_task_get_commands(&cmd);
    telemetry->cmd_pitch = cmd.pitch;
    telemetry->cmd_roll = cmd.roll;
    telemetry->cmd_yaw = cmd.yaw;
    telemetry->cmd_throttle = (uint16_t)cmd.throttle;

    if (xSemaphoreTake(wifiSendSemaphore, 0) == pdTRUE) {
        esp_err_t result = esp_now_send_packet(bridge_mac, &packet);
        if (result != ESP_OK) {
            ESP_LOGW(TAG, "data callback send failed: %s", esp_err_to_name(result));
            xSemaphoreGive(wifiSendSemaphore);
        }
    }
}

/**
 * @brief Logs the drone config that was loaded at boot.
 */
static void print_config(void)
{
    struct nvs_drone_cfg_t cfg;
    drone_config_snapshot(&cfg);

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

/**
 * @brief Range-checks a drone config update before it is applied.
 *
 * The checks are written as `!(x >= lo)` so that a NaN fails every one. The first field found out
 * of range is logged.
 *
 * @param p The update to check.
 * @return ESP_OK if every field is acceptable, ESP_FAIL otherwise.
 */
static esp_err_t drone_config_valid(const struct drone_config_telemetry_t *p)
{
    if (!(p->min_throttle >= MOTOR_SPEED_MIN && p->min_throttle <= MOTOR_SPEED_HALF)) {
        ESP_LOGE(TAG, "Config rejected: min_throttle %.0f not in 1000-1500", p->min_throttle);
        return ESP_FAIL;
    }

    if (!(p->max_throttle >= p->min_throttle + 200.0f && p->max_throttle <= MOTOR_SPEED_MAX)) {
        ESP_LOGE(TAG, "Config rejected: max_throttle %.0f must be 200+ above min and <= 2000",
                 p->max_throttle);
        return ESP_FAIL;
    }

    if (!(p->max_rate > 0.0f && p->max_rate <= 1000.0f)) {
        ESP_LOGE(TAG, "Config rejected: max_rate %.1f not in 0-1000", p->max_rate);
        return ESP_FAIL;
    }

    if (!(p->max_angle > 0.0f && p->max_angle <= 45.0f)) {
        ESP_LOGE(TAG, "Config rejected: max_angle %.1f not in 0-45", p->max_angle);
        return ESP_FAIL;
    }

    if (!(p->fail_angle > p->max_angle && p->fail_angle <= 80.0f)) {
        ESP_LOGE(TAG, "Config rejected: fail_angle %.1f must be above max_angle and <= 80",
                 p->fail_angle);
        return ESP_FAIL;
    }

    if (!(p->gyro_alpha >= 0.05f && p->gyro_alpha <= 1.0f)) {
        ESP_LOGE(TAG, "Config rejected: gyro_alpha %.3f not in 0.05-1", p->gyro_alpha);
        return ESP_FAIL;
    }

    if (p->coms_timeout_us < 100000 || p->coms_timeout_us > 10000000) {
        ESP_LOGE(TAG, "Config rejected: coms_timeout %lu us not in 0.1-10 s",
                 (unsigned long)p->coms_timeout_us);
        return ESP_FAIL;
    }

    if (p->critical_voltage > p->low_voltage) {
        ESP_LOGE(TAG, "Config rejected: critical voltage %u mV is above low voltage %u mV",
                 p->critical_voltage, p->low_voltage);
        return ESP_FAIL;
    }

    if (!(p->low_voltage >= 13800 && p->low_voltage <= 14200)) {
        ESP_LOGE(TAG, "Config rejected: low voltage %u mV not in 13800-14200", p->low_voltage);
        return ESP_FAIL;
    }

    if (!(p->critical_voltage >= 13400 && p->critical_voltage <= 13799)) {
        ESP_LOGE(TAG, "Config rejected: critical voltage %u mV not in 13800-14200",
                 p->critical_voltage);
        return ESP_FAIL;
    }

    return ESP_OK;
}

/**
 * @brief Range-checks a PID gain update before it is applied.
 *
 * The group must exist (yaw has no angle loop), the D-term filter coefficient must be in
 * MIN_DTERM_ALPHA to 1, and each gain in 0 to MAX_PID_GAIN. The checks are written as
 * `!(x >= lo && x <= hi)` so that a NaN fails every one, and a negative gain, which would invert
 * the control, is rejected. The first problem found is logged.
 *
 * @param p The update to check.
 * @return ESP_OK if every field is acceptable, ESP_FAIL otherwise.
 */
static esp_err_t drone_config_pid_valid(const struct pid_config_telemetry_t *p)
{
    if (p->mode > 1) {
        ESP_LOGE(TAG, "PID Config rejected: mode %u not in 0-1", p->mode);
        return ESP_FAIL;
    }

    if (p->axis > 1) {
        ESP_LOGE(TAG, "PID Config rejected: axis %u not in 0-1", p->axis);
        return ESP_FAIL;
    }

    if (p->mode == 1 && p->axis > 0) {
        ESP_LOGE(TAG, "PID Config rejected: yaw (axis %u) has no angle gains (mode %u)", p->axis,
                 p->mode);
        return ESP_FAIL;
    }

    if (!(p->d_alpha >= MIN_DTERM_ALPHA && p->d_alpha <= 1.0f)) {
        ESP_LOGE(TAG, "PID Config rejected: d_alpha %.3f not in %.2f-1", p->d_alpha,
                 MIN_DTERM_ALPHA);
        return ESP_FAIL;
    }

    if (!(p->kp >= 0.0f && p->kp <= MAX_PID_GAIN)) {
        ESP_LOGE(TAG, "PID Config rejected: kp %.3f not in 0-%.0f", p->kp, MAX_PID_GAIN);
        return ESP_FAIL;
    }

    if (!(p->ki >= 0.0f && p->ki <= MAX_PID_GAIN)) {
        ESP_LOGE(TAG, "PID Config rejected: ki %.3f not in 0-%.0f", p->ki, MAX_PID_GAIN);
        return ESP_FAIL;
    }

    if (!(p->kd >= 0.0f && p->kd <= MAX_PID_GAIN)) {
        ESP_LOGE(TAG, "PID Config rejected: kd %.3f not in 0-%.0f", p->kd, MAX_PID_GAIN);
        return ESP_FAIL;
    }

    return ESP_OK;
}

void drone_config_snapshot(struct nvs_drone_cfg_t *out)
{
    xSemaphoreTake(droneCfgMutex, portMAX_DELAY);
    *out = droneCfg;
    xSemaphoreGive(droneCfgMutex);
}

esp_err_t drone_config_general_update(struct drone_config_telemetry_t *packet)
{
    if (drone_config_valid(packet)) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(droneCfgMutex, portMAX_DELAY);
    droneCfg.max_rate = packet->max_rate;
    droneCfg.max_angle = packet->max_angle;
    droneCfg.fail_angle = packet->fail_angle;
    droneCfg.min_throttle = packet->min_throttle;
    droneCfg.max_throttle = packet->max_throttle;
    droneCfg.coms_timeout_us = packet->coms_timeout_us;
    droneCfg.low_voltage = packet->low_voltage;
    droneCfg.critical_voltage = packet->critical_voltage;
    droneCfg.gyro_alpha = packet->gyro_alpha;
    xSemaphoreGive(droneCfgMutex);

    pid_task_drone_config_changed();

    ESP_LOGI(TAG, "Drone config updated live (not yet saved to flash)");
    return ESP_OK;
}

esp_err_t drone_config_pid_update(const struct pid_config_telemetry_t *packet)
{
    if (drone_config_pid_valid(packet)) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(droneCfgMutex, portMAX_DELAY);
    struct nvs_pid_cfg_t *gains;
    if (packet->mode) {
        gains = &droneCfg.angle_pitch_roll;
    } else {
        gains = (packet->axis == 1) ? &droneCfg.rate_yaw : &droneCfg.rate_pitch_roll;
    }

    gains->kp = packet->kp;
    gains->ki = packet->ki;
    gains->kd = packet->kd;
    gains->dtermAlpha = packet->d_alpha;
    xSemaphoreGive(droneCfgMutex);

    pid_task_drone_config_changed();
    pid_task_reset_controllers();

    ESP_LOGI(TAG, "Drone PID updated live (not yet saved to flash)");
    return ESP_OK;
}

esp_err_t drone_config_flash_save(void)
{
    // Get snapshot
    struct nvs_drone_cfg_t snapshot;
    drone_config_snapshot(&snapshot);
    CHECK_ERR(device_config_save("droneCfg", &snapshot, sizeof(struct nvs_drone_cfg_t)),
              "Failed to update cfg to NVS");
    return ESP_OK;
}

esp_err_t init_drone(void)
{
    droneCfgMutex = xSemaphoreCreateMutex();
    if (!droneCfgMutex) {
        ESP_LOGE(TAG, "Failed to create droneCfg Mutex");
        return ESP_ERR_NO_MEM;
    }

    // Take mutex while we setup the config state
    xSemaphoreTake(droneCfgMutex, portMAX_DELAY);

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

    // Done with mutex for now
    xSemaphoreGive(droneCfgMutex);

    // Display loaded config
    print_config();

    // ADC for measuring the battery voltage
    CHECK_ERR_NO_LOG(adc_init(BOARD_VBAT_ADC_UNIT, BOARD_VBAT_ADC_CHANNEL));

    // Start the imu setup task
    CHECK_ERR(imu_init(&imuPins), "IMU init failed");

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
    CHECK_ERR_NO_LOG(esc_pwm_init(&motorPins, MOTOR_SPEED_MIN));

    // Mutex protecting droneState - must exist before task startup
    droneState.mutex = xSemaphoreCreateMutex();
    if (droneState.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create droneState mutex");
        return ESP_ERR_NO_MEM;
    }

    // Initialise a callback for returning info back to the PC app
    timer_task_callback_init(TELEMETRY_PERIOD_US, system_data_callback);

    // Initialise a callback for checking battery voltage
    timer_task_callback_init(BATTERY_PERIOD_US, battery_callback);

    // Create the 2 control Tasks
    CHECK_ERR(input_task_init(), "Input task init failed");
    CHECK_ERR(pid_task_init(), "PID task init failed");

    return ESP_OK;
}

/* ESC programming mode - bypasses flight control entirely so the throttle
 * channel drives all 4 ESCs directly, allowing entry to the ESC's own
 * programming menu (which requires seeing max throttle on power-up). */

/**
 * @brief Task for ESC programming mode: copies the throttle stick straight to all four ESCs.
 *
 * Does nothing until the remote has been heard once, so the max-throttle signal the ESCs need to
 * see at power-up is not overwritten.
 *
 * @param pvParams Unused task argument.
 */
static void esc_program_task(void *pvParams)
{
    ARG_UNUSED(pvParams);

    while (1) {
        xSemaphoreTake(droneState.mutex, portMAX_DELAY);
        int64_t lastRemoteTime = droneState.lastRemoteTime;
        xSemaphoreGive(droneState.mutex);

        // Leave the startup duty cycle untouched until the remote actually
        // connects - otherwise the command's zeroed default would
        // immediately stomp the max-throttle signal the ESCs need to see.
        if (lastRemoteTime != 0) {
            struct target_parameters_t cmd;
            input_task_get_commands(&cmd);
            uint16_t duty = (uint16_t)cmd.throttle;
            for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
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
    CHECK_ERR_NO_LOG(esc_pwm_init(&motorPins, MOTOR_SPEED_MAX));

    // Only the remote is needed for this
    const uint8_t *macs[] = {remote_mac};
    CHECK_ERR_NO_LOG(esp_now_module_init(macs, 1));

    while (!wifiQueue) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    droneCfgMutex = xSemaphoreCreateMutex();
    if (droneCfgMutex == NULL) {
        ESP_LOGE(TAG, "Failed to create droneCfg Mutex");
        return ESP_ERR_NO_MEM;
    }

    droneCfg = droneDefaults;
    droneCfg.min_throttle = MOTOR_SPEED_MIN;
    droneCfg.max_throttle = MOTOR_SPEED_MAX;

    droneState.mutex = xSemaphoreCreateMutex();
    if (droneState.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create droneState mutex");
        return ESP_FAIL;
    }

    // Reuse the input task to keep the pilot's command updated from REMOTE packets
    CHECK_ERR(input_task_init(), "Input task init failed");

    BaseType_t result = xTaskCreate(esc_program_task, "ESC_PROGRAM_TASK",
                                    configMINIMAL_STACK_SIZE * 2, NULL, tskIDLE_PRIORITY + 2, NULL);
    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

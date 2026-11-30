/*
 *****************************************************************************
 * File: pid_task.c
 * Author: Jack Cairns
 * Date: 05-07-2026
 * Brief: Flight control task: IMU in, rate/angle PID loops, motor mixing out.
 *****************************************************************************
 */

#include "pid_task.h"

#include "common_functions.h"
#include "device_config.h"
#include "drone.h"
#include "input_task.h"
#include "imu.h"
#include "motors.h"
#include "pid.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <string.h>

#define TAG "PID_TASK"

#define PID_TASK_STACK 4096
#define PID_TASK_PRIO  (tskIDLE_PRIORITY + 4)

#define NOMINAL_DT_S               0.0025f
#define MIN_DT_S                   0.001f
#define MAX_DT_S                   0.010f
#define IMU_TIMEOUT_MS             50
#define IMU_TIMEOUT_TICKS          pdMS_TO_TICKS(IMU_TIMEOUT_MS)
#define CRITICAL_THROTTLE_FRACTION 0.5f
#define UPSET_ANGLE                90.0f

// Landing profile used by landing_ceiling_step()
#define LANDING_HOLD_S                1.0f   // keep the throttle while it levels out
#define LANDING_DESCENT_US_PER_S      40.0f  // gentle descent once level (hover to idle ~7 s)
#define LANDING_FAST_DESCENT_US_PER_S 120.0f // if it has not levelled out
#define LANDING_LEVEL_ANGLE           20.0f  // deg: "levelled out" below this

// Static mixer trims (us, in the same sign as the PID outputs)
#define TRIM_REF_THROTTLE 1325.0f
#define PITCH_TRIM_US     (-17.0f) // negative = front motors faster (nose-heavy frame)
#define ROLL_TRIM_US      0.0f
#define YAW_TRIM_US       45.0f // CW motors are stronger, this slows them

struct pid_feedback_t {
    struct pid_result_t pitch;
    struct pid_result_t roll;
    struct pid_result_t yaw;
};

struct flight_cfg_t {
    float minThrottle;
    float maxThrottle;
    float maxRate;
    float maxAngle;
    float failAngle;
    float gyroAlpha; // gyro low-pass coefficient, 1 = unfiltered
    uint16_t criticalVoltage;
    int64_t comsTimeoutUs;
};

// What one control cycle needs from the shared drone state, taken once under the lock.
struct flight_inputs_t {
    struct target_parameters_t cmd; // the pilot's command (sticks as deg/s, throttle in us)
    uint8_t armed;
    uint8_t landing; // a failsafe is active on an armed drone: level out and land
    uint16_t battery;
    enum flight_mode_t mode;
};

static TaskHandle_t pidTaskHandle = NULL;

// Atomic signals that a state change occured
static atomic_bool cfgDirty = false;
static atomic_bool resetDirty = false;

// Longest gap between control cycles since telemetry last asked (us)
static atomic_uint_fast32_t loopDtMaxUs = 0;

// Co-efficients for the PID control loops (owned by the PID task)
static struct pid_parameters_t ratePid;
static struct pid_parameters_t rateZPid;
static struct pid_parameters_t anglePid;

// Running P/I/D state for each of the 5 control loops (owned by the PID task)
static struct pid_feedback_t pidRate;
static struct pid_feedback_t pidAngle;

// The latest results, private to the PID task. Other tasks get them through pidStateQueue.
static struct pid_final_t outputPID;
static struct pwm_t motors;
static struct imu_packet_t attitude;

// One-deep mailbox holding the newest struct pid_snapshot_t. The PID task overwrites it, readers
// peek at it, so a reader always sees one consistent snapshot and nobody ever blocks.
static QueueHandle_t pidStateQueue = NULL;

/**
 * @brief Publishes the current attitude, PID outputs and motor values for telemetry.
 *
 * Called at the top of every control-loop iteration, so every path through the loop (including the
 * early failsafe `continue`s) is covered, with the previous cycle's results.
 */
static void publish_state(void)
{
    struct pid_snapshot_t snapshot = {.attitude = attitude, .pid = outputPID, .motors = motors};
    xQueueOverwrite(pidStateQueue, &snapshot);
}

void pid_task_get_snapshot(struct pid_snapshot_t *out)
{
    if (!pidStateQueue || xQueuePeek(pidStateQueue, out, 0) != pdTRUE) {
        // Clear output buffer on fail
        memset(out, 0, sizeof(*out));
    }
}

void pid_task_drone_config_changed(void)
{
    atomic_store(&cfgDirty, true);
}

void pid_task_reset_controllers(void)
{
    atomic_store(&resetDirty, true);
}

/**
 * @brief Records a control-cycle interval for the loop-timing telemetry.
 *
 * Only the longest interval since telemetry last asked is kept.
 *
 * @param dtUs Interval between two control cycles, in microseconds.
 */
static void note_loop_dt(uint32_t dtUs)
{
    if (dtUs > atomic_load(&loopDtMaxUs)) {
        atomic_store(&loopDtMaxUs, dtUs);
    }
}

uint16_t pid_task_take_loop_dt_max_us(void)
{
    uint32_t worst = atomic_exchange(&loopDtMaxUs, 0);
    return (worst >= UINT16_MAX) ? UINT16_MAX : (uint16_t)worst;
}

/**
 * @brief Limits one axis' PID output to the authority it is allowed over the motors.
 *
 * @param output PID output in microseconds.
 * @return The output clamped to +/- MAX_MOTOR_ADJUSTMENT.
 */
static float limit_adjustment(float output)
{
    return constrainf(output, -MAX_MOTOR_ADJUSTMENT, MAX_MOTOR_ADJUSTMENT);
}

/**
 * @brief Copies everything the control loop needs from the drone config and reloads the PID gains.
 *
 * @param cfg Receives the loop's private copy of the settings.
 */
static void load_drone_config(struct flight_cfg_t *cfg)
{
    struct nvs_drone_cfg_t snapshot;
    drone_config_snapshot(&snapshot);

    cfg->minThrottle = (float)snapshot.min_throttle;
    cfg->maxThrottle = (float)snapshot.max_throttle;
    cfg->maxRate = (float)snapshot.max_rate;
    cfg->maxAngle = (float)snapshot.max_angle;
    cfg->failAngle = (float)snapshot.fail_angle;
    cfg->gyroAlpha = snapshot.gyro_alpha;
    cfg->comsTimeoutUs = snapshot.coms_timeout_us;
    cfg->criticalVoltage = snapshot.critical_voltage;

    pid_init_params(&ratePid, snapshot.rate_pitch_roll.kp, snapshot.rate_pitch_roll.kd,
                    snapshot.rate_pitch_roll.ki, snapshot.rate_pitch_roll.dtermAlpha);
    pid_init_params(&rateZPid, snapshot.rate_yaw.kp, snapshot.rate_yaw.kd, snapshot.rate_yaw.ki,
                    snapshot.rate_yaw.dtermAlpha);
    pid_init_params(&anglePid, snapshot.angle_pitch_roll.kp, snapshot.angle_pitch_roll.kd,
                    snapshot.angle_pitch_roll.ki, snapshot.angle_pitch_roll.dtermAlpha);
}

/**
 * @brief Clears the running state of every control loop, and the PID outputs.
 */
static void reset_pid_controllers(void)
{
    pid_reset(&pidRate.pitch);
    pid_reset(&pidRate.roll);
    pid_reset(&pidRate.yaw);
    pid_reset(&pidAngle.pitch);
    pid_reset(&pidAngle.roll);

    outputPID.pitch_pid = 0.0f;
    outputPID.roll_pid = 0.0f;
    outputPID.yaw_pid = 0.0f;
}

/**
 * @brief Drives all four ESCs to minimum throttle.
 *
 * Also clears the controllers, so no integrator can wind up while the motors are not being driven.
 *
 * @param cfg The loop's settings (for the minimum throttle).
 */
static void stop_motors(const struct flight_cfg_t *cfg)
{
    uint16_t minThrottle = (uint16_t)cfg->minThrottle;

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        esc_pwm_set_duty_cycle((MotorIndex)i, minThrottle);
    }

    motors.motorA = minThrottle;
    motors.motorB = minThrottle;
    motors.motorC = minThrottle;
    motors.motorD = minThrottle;

    reset_pid_controllers();
}

/**
 * @brief Low-pass filters the gyro rates in place.
 *
 * The BNO085's fused angles are used as they are. The first sample seeds the filter.
 *
 * @param sample IMU sample whose rates are filtered.
 * @param alpha  Filter coefficient from the drone config (1 = unfiltered).
 */
static void filter_rates(struct imu_packet_t *sample, float alpha)
{
    static struct imu_packet_t filtered;
    static uint8_t seeded = 0;

    if (!seeded) {
        filtered = *sample;
        seeded = 1;
        return;
    }

    filtered.pitchRate += alpha * (sample->pitchRate - filtered.pitchRate);
    filtered.rollRate += alpha * (sample->rollRate - filtered.rollRate);
    filtered.yawRate += alpha * (sample->yawRate - filtered.yawRate);

    sample->pitchRate = filtered.pitchRate;
    sample->rollRate = filtered.rollRate;
    sample->yawRate = filtered.yawRate;
}

/**
 * @brief Latches the angle failsafe, leaving the drone armed so it can level itself and land.
 *
 * Once latched, the control loop forces STABILISE with a level target and a throttle that can only
 * go down. Does nothing if the failsafe is already active.
 */
static void angle_failsafe_land(void)
{
    xSemaphoreTake(droneState.mutex, portMAX_DELAY);
    if (droneState.status_mask & ANGLE_FAIL) {
        xSemaphoreGive(droneState.mutex);
        return;
    }

    droneState.status_mask |= ANGLE_FAIL;
    xSemaphoreGive(droneState.mutex);

    ESP_LOGE(TAG, "FAILSAFE: angles Pitch %.1f, Roll %.1f - levelling and landing",
             attitude.pitchAngle, attitude.rollAngle);
    ESP_LOGW(TAG, "FAILSAFE: Throttle down and level to reset once landed");
}

/**
 * @brief Latches the angle failsafe and disarms, cutting the motors.
 *
 * Used when the drone is beyond recovery (UPSET_ANGLE). Applies even if a landing was already in
 * progress.
 */
static void angle_failsafe_cut(void)
{
    xSemaphoreTake(droneState.mutex, portMAX_DELAY);
    uint8_t wasArmed = droneState.armed;
    droneState.status_mask |= ANGLE_FAIL;
    droneState.armed = 0;
    xSemaphoreGive(droneState.mutex);

    if (wasArmed) {
        ESP_LOGE(TAG, "FAILSAFE: upset, motors cut. Pitch %.1f, Roll %.1f", attitude.pitchAngle,
                 attitude.rollAngle);
        ESP_LOGW(TAG, "FAILSAFE: Level the drone and throttle down to reset");
    }
}

/**
 * @brief Latches the comms failsafe once the remote has been silent too long, leaving the drone
 * armed to land.
 *
 * Like the angle failsafe, the control loop then levels the drone and lands it. Only applies to an
 * armed drone. Does nothing if the failsafe is already active.
 *
 * @param cfg The loop's settings (for the timeout shown in the log).
 */
static void comms_failsafe_land(const struct flight_cfg_t *cfg)
{
    xSemaphoreTake(droneState.mutex, portMAX_DELAY);
    if ((droneState.status_mask & COMS_FAIL) || !droneState.armed) {
        xSemaphoreGive(droneState.mutex);
        return;
    }

    droneState.status_mask |= COMS_FAIL;
    xSemaphoreGive(droneState.mutex);

    ESP_LOGE(TAG, "FAILSAFE: No wifi link for %lld ms - levelling and landing",
             cfg->comsTimeoutUs / 1000);
    ESP_LOGW(TAG, "FAILSAFE: Throttle down once the link is back to regain control");
}

/**
 * @brief Works out how the landing throttle ceiling comes down while a failsafe is active.
 *
 * The pilot's throttle is capped at the ceiling, which starts at the throttle when the failsafe
 * tripped, so it can never rise above that. The profile is: hold for LANDING_HOLD_S so the drone
 * can level itself, then come down gently while it is reasonably level, or faster if it has not
 * recovered. Once the ceiling falls below idle the motors stop.
 *
 * @param ceiling       Current ceiling in microseconds.
 * @param secondsActive Time since the failsafe tripped, in seconds.
 * @param dt            Time since the previous cycle, in seconds.
 * @param cfg           The loop's settings (for the minimum throttle).
 * @return The ceiling to use for the next cycle.
 */
static float landing_ceiling_step(float ceiling, float secondsActive, float dt,
                                  const struct flight_cfg_t *cfg)
{
    if (secondsActive < LANDING_HOLD_S) {
        return ceiling;
    }

    float worstAngle = fmaxf(fabsf(attitude.pitchAngle), fabsf(attitude.rollAngle));
    float rate = (worstAngle < LANDING_LEVEL_ANGLE) ? LANDING_DESCENT_US_PER_S
                                                    : LANDING_FAST_DESCENT_US_PER_S;

    // Never below the minimum throttle: once under idle the motors are stopped anyway
    return fmaxf(ceiling - rate * dt, cfg->minThrottle);
}

/**
 * @brief Decides how much throttle the pilot is allowed, given the battery voltage.
 *
 * The result replaces the stick throttle for this cycle, and anything below idle stops the motors.
 * With a critical battery, take-off is refused on the ground, and in the air the motors are never
 * cut: throttle is limited to half of the throttle range (CRITICAL_THROTTLE_FRACTION).
 *
 * @param throttle  Throttle from the stick, in microseconds.
 * @param batteryMv Battery voltage in millivolts.
 * @param cfg       The loop's settings.
 * @return The throttle to use, in microseconds.
 */
static float battery_throttle_limit(float throttle, uint16_t batteryMv,
                                    const struct flight_cfg_t *cfg)
{
    // Whether the motors were being driven on the previous cycle (PID task only)
    static uint8_t flying = 0;

    if (batteryMv < cfg->criticalVoltage) {
        if (!flying) {
            return cfg->minThrottle;
        }

        // In the air: never cut out. Limit the throttle to 50% of the range
        float cap =
            cfg->minThrottle + CRITICAL_THROTTLE_FRACTION * (cfg->maxThrottle - cfg->minThrottle);
        throttle = (throttle > cap) ? cap : throttle;
    }

    flying = throttle >= (cfg->minThrottle + IDLE_OFFSET);
    return throttle;
}

/**
 * @brief Mixes the throttle with the latest PID outputs into each motor's duty cycle and writes
 * them to the ESCs.
 *
 * The static trims are added first, scaled by throttle so they fade out near idle. Each motor is
 * clamped between idle and the maximum throttle.
 *
 * Sign convention: positive pitch makes the rear motors faster, so the front tips down. Positive
 * roll makes the left motors faster, so the right side tips down. Positive yaw makes motors A and C
 * faster, so the frame turns left (counter-clockwise from above), matching the sensor's positive
 * yaw.
 *
 * @param throttle Throttle for this cycle, in microseconds.
 * @param cfg      The loop's settings.
 */
static void update_escs(float throttle, const struct flight_cfg_t *cfg)
{
    float idle = cfg->minThrottle + IDLE_OFFSET;
    float max = cfg->maxThrottle;

    // Trims grow with thrust (0 at idle, full at the reference throttle, capped at 1.5x)
    float trimScale = constrainf((throttle - idle) / (TRIM_REF_THROTTLE - idle), 0.0f, 1.5f);
    float pitch = outputPID.pitch_pid + PITCH_TRIM_US * trimScale;
    float roll = outputPID.roll_pid + ROLL_TRIM_US * trimScale;
    float yaw = outputPID.yaw_pid + YAW_TRIM_US * trimScale;

    // Front left
    motors.motorA = (uint16_t)constrainf(throttle - pitch + roll + yaw, idle, max);
    // Rear left
    motors.motorB = (uint16_t)constrainf(throttle + pitch + roll - yaw, idle, max);
    // Rear right
    motors.motorC = (uint16_t)constrainf(throttle + pitch - roll + yaw, idle, max);
    // Front right
    motors.motorD = (uint16_t)constrainf(throttle - pitch - roll - yaw, idle, max);

    esc_pwm_set_duty_cycle(MOTOR_A, motors.motorA);
    esc_pwm_set_duty_cycle(MOTOR_B, motors.motorB);
    esc_pwm_set_duty_cycle(MOTOR_C, motors.motorC);
    esc_pwm_set_duty_cycle(MOTOR_D, motors.motorD);
}

/**
 * @brief Checks the pitch and roll angle limits.
 *
 * Past UPSET_ANGLE the drone is beyond recovery: the motors are cut. Past the fail angle the
 * landing failsafe is only latched.
 *
 * @param cfg The loop's settings (for the fail angle).
 * @return true if the motors were cut and the caller should skip this cycle, false otherwise.
 */
static uint8_t check_upset(const struct flight_cfg_t *cfg)
{
    float worstAngle = fmaxf(fabsf(attitude.pitchAngle), fabsf(attitude.rollAngle));

    if (worstAngle > UPSET_ANGLE) {
        angle_failsafe_cut();
        stop_motors(cfg);
        return 1;
    }

    if (worstAngle > cfg->failAngle) {
        angle_failsafe_land();
    }

    return 0;
}

/**
 * @brief Takes the shared drone state, then latches and clears the angle and comms failsafes.
 *
 * The angle failsafe clears once the throttle stick is down and the drone is level. The comms
 * failsafe latches when the remote goes silent and clears only once the link is back and the
 * throttle stick is down, so a stale or returning stick cannot take over mid-descent. `landing` in
 * the result is set when either is active on an armed drone.
 *
 * @param now Current time in microseconds.
 * @param cfg The loop's settings.
 * @return The inputs for this control cycle, including whether to land.
 */
static struct flight_inputs_t update_failsafes(int64_t now, const struct flight_cfg_t *cfg)
{
    xSemaphoreTake(droneState.mutex, portMAX_DELAY);
    uint8_t statusMask = droneState.status_mask;
    int64_t lastRemoteTime = droneState.lastRemoteTime;
    struct flight_inputs_t in = {
        .armed = droneState.armed, .battery = droneState.battery, .mode = droneState.mode};
    xSemaphoreGive(droneState.mutex);

    input_task_get_commands(&in.cmd);

    float idle = cfg->minThrottle + IDLE_OFFSET;

    // Check Angle Failsafe
    if (statusMask & ANGLE_FAIL) {
        uint8_t throttle_safe = in.cmd.throttle < idle;
        uint8_t level = (fabsf(attitude.pitchAngle) < 5) && (fabsf(attitude.rollAngle) < 5);
        if (throttle_safe && level) {
            ESP_LOGI(TAG, "Angle Failsafe cleared");
            xSemaphoreTake(droneState.mutex, portMAX_DELAY);
            droneState.status_mask &= ~ANGLE_FAIL;
            xSemaphoreGive(droneState.mutex);
            statusMask &= ~ANGLE_FAIL;
        }
    }

    // Check Comms Failsafe
    if (now - lastRemoteTime > cfg->comsTimeoutUs) {
        if (in.armed && !(statusMask & COMS_FAIL)) {
            comms_failsafe_land(cfg);
            statusMask |= COMS_FAIL;
        }
    } else if ((statusMask & COMS_FAIL) && in.cmd.throttle < idle) {
        xSemaphoreTake(droneState.mutex, portMAX_DELAY);
        droneState.status_mask &= ~COMS_FAIL;
        xSemaphoreGive(droneState.mutex);
        statusMask &= ~COMS_FAIL;
        ESP_LOGI(TAG, "Comms failsafe cleared - link restored");
    }

    in.landing = in.armed && (statusMask & (ANGLE_FAIL | COMS_FAIL));
    return in;
}

/**
 * @brief Works out the throttle for this cycle: the stick, limited by the battery and, while
 * landing, by a ceiling.
 *
 * The ceiling starts at the throttle in use when the failsafe tripped, so the pilot can lower the
 * throttle but never raise it, and it then comes down on its own.
 *
 * @param in  This cycle's inputs.
 * @param now Current time in microseconds.
 * @param dt  Time since the previous cycle, in seconds.
 * @param cfg The loop's settings.
 * @return The throttle to use, in microseconds.
 */
static float limit_throttle(const struct flight_inputs_t *in, int64_t now, float dt,
                            const struct flight_cfg_t *cfg)
{
    static uint8_t landingActive = 0;
    static float landingCeiling = 0.0f;
    static int64_t landingStartUs = 0;

    float throttle = battery_throttle_limit(in->cmd.throttle, in->battery, cfg);

    if (!in->landing) {
        landingActive = 0;
        return throttle;
    }

    if (!landingActive) {
        landingActive = 1;
        landingCeiling = throttle;
        landingStartUs = now;
    }

    float seconds = (float)(now - landingStartUs) * 1e-6f;
    landingCeiling = landing_ceiling_step(landingCeiling, seconds, dt, cfg);
    return fminf(throttle, landingCeiling);
}

/**
 * @brief Runs one pass of the rate and angle controllers for the current mode, then writes the
 * result to the ESCs.
 *
 * While landing, the sticks are ignored: the target is level with no yaw, whatever mode the pilot
 * is in. The controllers are reset when the mode changes.
 *
 * @param in       This cycle's inputs.
 * @param throttle Throttle for this cycle, in microseconds.
 * @param dt       Time since the previous cycle, in seconds.
 * @param cfg      The loop's settings.
 */
static void run_controllers(const struct flight_inputs_t *in, float throttle, float dt,
                            const struct flight_cfg_t *cfg)
{
    static enum flight_mode_t lastMode = ACRO;

    enum flight_mode_t mode = in->landing ? STABILISE : in->mode;

    // Start from a clean slate when the flight mode changes
    if (mode != lastMode) {
        reset_pid_controllers();
        lastMode = mode;
    }

    float pitchRateSetpoint, rollRateSetpoint;

    if (mode == STABILISE) {
        // ANGLE MODE: Cascaded control with outer angle loop
        float pitchAngleSetpoint = 0.0f;
        float rollAngleSetpoint = 0.0f;

        if (!in->landing) {
            // Map remote control inputs to angle setpoints
            pitchAngleSetpoint =
                mapf(in->cmd.pitch, -cfg->maxRate, cfg->maxRate, -cfg->maxAngle, cfg->maxAngle);
            rollAngleSetpoint =
                mapf(in->cmd.roll, -cfg->maxRate, cfg->maxRate, -cfg->maxAngle, cfg->maxAngle);
        }

        pitchRateSetpoint =
            pid_update(&anglePid, &pidAngle.pitch, pitchAngleSetpoint, attitude.pitchAngle, dt);
        rollRateSetpoint =
            pid_update(&anglePid, &pidAngle.roll, rollAngleSetpoint, attitude.rollAngle, dt);
    } else {
        // RATE MODE: Direct rate control
        pitchRateSetpoint = in->cmd.pitch;
        rollRateSetpoint = in->cmd.roll;
    }

    // Yaw is still direct rate control in all control modes
    float yawRateSetpoint = in->landing ? 0.0f : in->cmd.yaw;

    // Each axis may only move a motor by MAX_MOTOR_ADJUSTMENT, so a bad
    // gain can't swing the motors across their whole range
    outputPID.pitch_pid = limit_adjustment(
        pid_update(&ratePid, &pidRate.pitch, pitchRateSetpoint, attitude.pitchRate, dt));
    outputPID.roll_pid = limit_adjustment(
        pid_update(&ratePid, &pidRate.roll, rollRateSetpoint, attitude.rollRate, dt));
    outputPID.yaw_pid = limit_adjustment(
        pid_update(&rateZPid, &pidRate.yaw, yawRateSetpoint, attitude.yawRate, dt));

    update_escs(throttle, cfg);
}

/**
 * @brief Main PID task loop, run once per IMU sample.
 *
 * Each cycle picks up config changes, filters the gyro, checks the angle limits and failsafes, then
 * (if armed and the stick is up) runs the controllers and updates the ESCs. If the IMU stops
 * reporting, the motors are stopped.
 *
 * @param pvParams Unused task argument.
 */
static void pid_control(void *pvParams)
{
    ARG_UNUSED(pvParams);

    // The IMU task creates its queue asynchronously
    while (!imuQueue) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    struct flight_cfg_t cfg;
    load_drone_config(&cfg);
    reset_pid_controllers();

    ESP_LOGI(TAG, "PID Task Setup");

    struct imu_packet_t sample;
    int64_t lastSampleUs = 0;
    uint8_t imuStalled = 0;

    while (1) {
        // Hand the previous cycle's results to telemetry (also covers the early `continue`s)
        publish_state();

        // Each new IMU sample paces one control cycle
        if (xQueueReceive(imuQueue, &sample, IMU_TIMEOUT_TICKS) != pdTRUE) {
            if (!imuStalled) {
                ESP_LOGE(TAG, "FAILSAFE: IMU stopped reporting");
                imuStalled = 1;
            }

            stop_motors(&cfg);
            note_loop_dt(IMU_TIMEOUT_MS * 1000);
            lastSampleUs = 0;
            continue;
        }

        imuStalled = 0;
        int64_t now = esp_timer_get_time();
        float dt = NOMINAL_DT_S;
        if (lastSampleUs != 0) {
            note_loop_dt((uint32_t)(now - lastSampleUs));
            dt = constrainf((float)(now - lastSampleUs) * 1e-6f, MIN_DT_S, MAX_DT_S);
        }

        lastSampleUs = now;

        if (atomic_exchange(&cfgDirty, false)) {
            load_drone_config(&cfg);
        }

        if (atomic_exchange(&resetDirty, false)) {
            reset_pid_controllers();
        }

        filter_rates(&sample, cfg.gyroAlpha);
        attitude = sample;

        if (check_upset(&cfg)) {
            continue;
        }

        struct flight_inputs_t in = update_failsafes(now, &cfg);
        float throttle = limit_throttle(&in, now, dt, &cfg);

        // Halt Motors if idle or not armed
        if (!in.armed || throttle < cfg.minThrottle + IDLE_OFFSET) {
            stop_motors(&cfg);
            continue;
        }

        run_controllers(&in, throttle, dt, &cfg);
    }
}

esp_err_t pid_task_init(void)
{
    pidStateQueue = xQueueCreate(1, sizeof(struct pid_snapshot_t));
    if (!pidStateQueue) {
        return ESP_ERR_NO_MEM;
    }

    BaseType_t result = xTaskCreatePinnedToCore(pid_control, "PID_TASK", PID_TASK_STACK, NULL,
                                                PID_TASK_PRIO, &pidTaskHandle, (BaseType_t)1);
    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

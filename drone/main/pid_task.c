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

// Expected time between IMU samples (must match REPORT_FREQUENCY in imu.cpp).
// Only used for the first cycle and to bound the measured dt.
#define NOMINAL_DT_S 0.0025f
#define MIN_DT_S     0.001f
#define MAX_DT_S     0.010f

// If no IMU sample arrives for this long the motors are stopped
#define IMU_TIMEOUT_MS    50
#define IMU_TIMEOUT_TICKS pdMS_TO_TICKS(IMU_TIMEOUT_MS)

// Smallest D-term filter coefficient accepted from the ground station
#define MIN_DTERM_ALPHA 0.01f

#define CRITICAL_THROTTLE_FRACTION 0.5f

// Past the configured fail angle, or with the remote silent, the drone levels itself and lands.
// Past this angle it is upside down and the motors are cut instead.
#define UPSET_ANGLE 90.0f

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

// The PID task's private copy of the values it needs from droneCfg, refreshed
// only when the config changes so the loop never touches cfgMutex otherwise.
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

static TaskHandle_t pidTaskHandle = NULL;

// Set by other tasks, consumed by the PID task
static atomic_bool cfgDirty = false;
static atomic_bool gainsDirty = false;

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

// Publishes the current attitude / PID outputs / motor values for telemetry. Called at the top
// of every control loop iteration, so every path through the loop (including the early
// failsafe `continue`s) is covered with the previous cycle's results.
static void publish_state(void)
{
    struct pid_snapshot_t snapshot = {.attitude = attitude, .pid = outputPID, .motors = motors};
    xQueueOverwrite(pidStateQueue, &snapshot);
}

void pid_task_get_snapshot(struct pid_snapshot_t *out)
{
    // The telemetry timer can fire before pid_task_init() has created the queue
    if (!pidStateQueue || xQueuePeek(pidStateQueue, out, 0) != pdTRUE) {
        memset(out, 0, sizeof(*out));
    }
}

// Records a control-cycle interval for the loop-timing telemetry.
static void note_loop_dt(uint32_t dtUs)
{
    if (dtUs > atomic_load(&loopDtMaxUs)) {
        atomic_store(&loopDtMaxUs, dtUs);
    }
}

uint16_t pid_task_take_loop_dt_max_us(void)
{
    uint32_t worst = atomic_exchange(&loopDtMaxUs, 0);
    return (worst > UINT16_MAX) ? UINT16_MAX : (uint16_t)worst;
}

// Limits one axis' PID output to the authority it is allowed over the motors.
static float limit_authority(float output)
{
    return constrainf(output, -MAX_MOTOR_ADJUSTMENT, MAX_MOTOR_ADJUSTMENT);
}

// Copies everything the control loop needs out of droneCfg.
static void load_config(struct flight_cfg_t *cfg)
{
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    struct nvs_drone_cfg_t snapshot = droneCfg;
    xSemaphoreGive(cfgMutex);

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

// Clears the running state of every control loop.
static void reset_controllers(void)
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

// Drives all 4 ESCs to minimum throttle. Also clears the controllers, so no
// integrator can wind up while the motors are not actually being driven.
static void stop_motors(const struct flight_cfg_t *cfg)
{
    uint16_t minThrottle = (uint16_t)cfg->minThrottle;

    for (uint8_t i = 0; i < NUMBER_OF_MOTORS; i++) {
        esc_pwm_set_duty_cycle((MotorIndex)i, minThrottle);
    }

    motors.motorA = minThrottle;
    motors.motorB = minThrottle;
    motors.motorC = minThrottle;
    motors.motorD = minThrottle;

    reset_controllers();
}

// Low-pass filters the gyro rates in place (the BNO085's fused angles are
// used as-is). `alpha` comes from the drone config (1 = unfiltered). The first
// sample seeds the filter.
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

// Latches the angle failsafe once pitch/roll exceeds the fail angle, but leaves the drone armed:
// the control loop then levels it out and lands it (forced STABILISE, throttle that can only go
// down). No-op if the failsafe is already active.
static void angle_failsafe_land(void)
{
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    if (droneData.status_mask & ANGLE_FAIL) {
        xSemaphoreGive(droneData.mutex);
        return;
    }

    droneData.status_mask |= ANGLE_FAIL;
    xSemaphoreGive(droneData.mutex);

    ESP_LOGE(TAG, "FAILSAFE: angles Pitch %.1f, Roll %.1f - levelling and landing",
             attitude.pitchAngle, attitude.rollAngle);
    ESP_LOGW(TAG, "FAILSAFE: Throttle down and level to reset once landed");
}

// The drone is beyond recovery (UPSET_ANGLE): latch the failsafe and disarm, which cuts the
// motors. Applies even if a landing was already in progress.
static void angle_failsafe_cut(void)
{
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    uint8_t wasArmed = droneData.armed;
    droneData.status_mask |= ANGLE_FAIL;
    droneData.armed = 0;
    xSemaphoreGive(droneData.mutex);

    if (wasArmed) {
        ESP_LOGE(TAG, "FAILSAFE: upset, motors cut. Pitch %.1f, Roll %.1f", attitude.pitchAngle,
                 attitude.rollAngle);
        ESP_LOGW(TAG, "FAILSAFE: Level the drone and throttle down to reset");
    }
}

// How the landing throttle ceiling comes down while either failsafe (angle or comms) is active.
//
// The pilot's throttle is capped at `ceiling` (which starts at the throttle at the moment the
// failsafe tripped, so it can never rise above that). Each control cycle this returns the ceiling
// for the next one; a lower ceiling means a gentler descent, and once it falls below
// minThrottle + IDLE_OFFSET the motors stop.
//
//   ceiling          current ceiling (us)
//   secondsActive    time since the failsafe tripped (s)
//   dt               time since the previous cycle (s)
//   cfg              minThrottle, maxThrottle, failAngle, ... for scaling
//   (the file-local `attitude` holds the current angles, if you want to wait until it is level)
//
// Profile:
//  1. Hold for LANDING_HOLD_S: the drone needs close to its hover thrust to level itself.
//  2. Then come down at LANDING_DESCENT_US_PER_S while it is reasonably level (a gentle descent
//     from hover to idle takes a few seconds).
//  3. If it has NOT recovered (still tilted beyond LANDING_LEVEL_ANGLE), come down faster so a
//     drone that cannot level out does not stay in the air, or buzz on the ground, for long.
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

// Latches the comms failsafe once the link to the remote has been silent for longer than the
// configured timeout. Like the angle failsafe it leaves the drone armed: the control loop levels
// it out and lands it. Only applies to an armed drone (a disarmed one has nothing to land).
static void comms_failsafe_land(const struct flight_cfg_t *cfg)
{
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    if ((droneData.status_mask & COMS_FAIL) || !droneData.armed) {
        xSemaphoreGive(droneData.mutex);
        return;
    }

    droneData.status_mask |= COMS_FAIL;
    xSemaphoreGive(droneData.mutex);

    ESP_LOGE(TAG, "FAILSAFE: No wifi link for %lld ms - levelling and landing",
             cfg->comsTimeoutUs / 1000);
    ESP_LOGW(TAG, "FAILSAFE: Throttle down once the link is back to regain control");
}

// Decides how much throttle the pilot is allowed, given the battery voltage.
// The returned value replaces the stick throttle for this control cycle;
// anything below (minThrottle + IDLE_OFFSET) stops the motors.
//
// With a critical battery:
//  - on the ground: take-off is refused
//  - in the air: the motors are never cut; throttle is limited to 50% of the
//    throttle range (CRITICAL_THROTTLE_FRACTION)
static float battery_throttle_limit(float throttle, uint16_t batteryMv,
                                    const struct flight_cfg_t *cfg)
{
    // Whether the motors were being driven on the previous cycle (PID task only)
    static uint8_t flying = 0;

    if (batteryMv < cfg->criticalVoltage) {
        if (!flying) {
            // On the ground: refuse to take off (also covers the first second
            // after boot, before the first battery reading arrives)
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

// Mixes throttle with the latest PID outputs into each motor's duty cycle
// and writes the results to the ESCs.
static void update_escs(float throttle, const struct flight_cfg_t *cfg)
{
    float idle = cfg->minThrottle + IDLE_OFFSET;
    float max = cfg->maxThrottle;

    // Trims grow with thrust (0 at idle, full at the reference throttle, capped at 1.5x)
    float trimScale = constrainf((throttle - idle) / (TRIM_REF_THROTTLE - idle), 0.0f, 1.5f);
    float pitch = outputPID.pitch_pid + PITCH_TRIM_US * trimScale;
    float roll = outputPID.roll_pid + ROLL_TRIM_US * trimScale;
    float yaw = outputPID.yaw_pid + YAW_TRIM_US * trimScale;

    // Positive pitch = rear motors faster = front tips down. Positive roll = left motors
    // faster = right side tips down. Positive yaw = A and C faster = the frame turns left
    // (counter-clockwise from above), matching the sensor's positive yaw.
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

void set_flight_mode(enum flight_mode_t mode)
{
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    uint8_t changed = (mode != droneData.mode);
    droneData.mode = mode;
    xSemaphoreGive(droneData.mutex);

    // The PID task notices the change itself and resets its controllers
    if (changed) {
        ESP_LOGI(TAG, "Control mode: %s", mode == STABILISE ? "Stabilise" : "Acro");
    }
}

void pid_task_config_changed(void)
{
    atomic_store(&cfgDirty, true);
}

esp_err_t pid_handle_config_update(struct pid_config_telemetry_t *packet)
{

    const char *axis_names[] = {"Pitch & Roll", "Yaw"};
    const char *mode_names[] = {"Rate", "Angle"};

    if (packet->axis > 1) {
        ESP_LOGE(TAG, "Invalid axis: %d", packet->axis);
        return ESP_FAIL;
    }

    if (packet->mode > 1) {
        ESP_LOGE(TAG, "Invalid mode: %d", packet->mode);
        return ESP_FAIL;
    }

    // Yaw only supports Rate mode
    if (packet->axis == 1 && packet->mode != 0) {
        ESP_LOGW(TAG, "Yaw axis only supports Rate mode, ignoring Angle request");
        packet->mode = 0;
    }

    // Keep the filter coefficient usable (this also catches NaN)
    float dAlpha = packet->d_alpha;
    if (!(dAlpha >= MIN_DTERM_ALPHA)) {
        dAlpha = MIN_DTERM_ALPHA;
    } else if (dAlpha > 1.0f) {
        dAlpha = 1.0f;
    }

    ESP_LOGI(TAG, "PID Update - %s %s: Kp=%.4f Ki=%.4f Kd=%.4f D-alpha=%.3f",
             axis_names[packet->axis], mode_names[packet->mode], packet->kp, packet->ki, packet->kd,
             dAlpha);

    // droneCfg is the single source of truth: write the gains there (so a
    // later CONFIG_SAVE persists them) and let the PID task pick them up.
    struct nvs_pid_cfg_t *gains;
    if (packet->mode) {
        gains = &droneCfg.angle_pitch_roll;
    } else {
        gains = (packet->axis == 1) ? &droneCfg.rate_yaw : &droneCfg.rate_pitch_roll;
    }

    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    gains->kp = packet->kp;
    gains->ki = packet->ki;
    gains->kd = packet->kd;
    gains->dtermAlpha = dAlpha;
    xSemaphoreGive(cfgMutex);

    // New gains also clear the integrators
    atomic_store(&gainsDirty, true);
    atomic_store(&cfgDirty, true);
    return ESP_OK;
}

// What one control cycle needs from the shared drone state, taken once under the lock.
struct flight_inputs_t {
    uint8_t armed;
    uint8_t landing; // a failsafe is active on an armed drone: level out and land
    uint16_t battery;
    enum flight_mode_t mode;
};

// Angle limits. Past UPSET_ANGLE the drone is beyond recovery: the motors are cut and this returns
// true so the caller skips the cycle. Past the fail angle it only latches the failsafe, and the
// drone then levels itself and lands (see update_failsafes / limit_throttle).
static bool check_upset(const struct flight_cfg_t *cfg)
{
    float worstAngle = fmaxf(fabsf(attitude.pitchAngle), fabsf(attitude.rollAngle));

    if (worstAngle > UPSET_ANGLE) {
        angle_failsafe_cut();
        stop_motors(cfg);
        return true;
    }

    if (worstAngle > cfg->failAngle) {
        angle_failsafe_land();
    }

    return false;
}

// Takes the shared drone state, then latches and clears the angle and comms failsafes.
//  - angle: clears once the throttle stick is down and the drone is level
//  - comms: latches when the remote goes silent; clears only once the link is back AND the
//    throttle stick is down, so a stale or returning stick cannot take over mid-descent
// `landing` in the result is set when either failsafe is active on an armed drone. (A disarmed
// drone, such as after the motors were cut for an upset, stays off.)
static struct flight_inputs_t update_failsafes(int64_t now, const struct flight_cfg_t *cfg)
{
    // Snapshot the shared fields once per cycle under the lock, then decide off the local
    // copies so the mutex isn't held for the whole control cycle
    xSemaphoreTake(droneData.mutex, portMAX_DELAY);
    uint8_t statusMask = droneData.status_mask;
    int64_t lastRemoteTime = droneData.lastRemoteTime;
    struct flight_inputs_t in = {
        .armed = droneData.armed, .battery = droneData.battery, .mode = droneData.mode};
    xSemaphoreGive(droneData.mutex);

    float idle = cfg->minThrottle + IDLE_OFFSET;

    if (statusMask & ANGLE_FAIL) {
        uint8_t throttle_safe = remoteIn.throttle < idle;
        uint8_t level = (fabsf(attitude.pitchAngle) < 5) && (fabsf(attitude.rollAngle) < 5);
        if (throttle_safe && level) {
            ESP_LOGI(TAG, "Angle Failsafe cleared");
            xSemaphoreTake(droneData.mutex, portMAX_DELAY);
            droneData.status_mask &= ~ANGLE_FAIL;
            xSemaphoreGive(droneData.mutex);
            statusMask &= ~ANGLE_FAIL;
        }
    }

    if (now - lastRemoteTime > cfg->comsTimeoutUs) {
        if (in.armed && !(statusMask & COMS_FAIL)) {
            comms_failsafe_land(cfg);
            statusMask |= COMS_FAIL;
        }
    } else if ((statusMask & COMS_FAIL) && remoteIn.throttle < idle) {
        xSemaphoreTake(droneData.mutex, portMAX_DELAY);
        droneData.status_mask &= ~COMS_FAIL;
        xSemaphoreGive(droneData.mutex);
        statusMask &= ~COMS_FAIL;
        ESP_LOGI(TAG, "Comms failsafe cleared - link restored");
    }

    in.landing = in.armed && (statusMask & (ANGLE_FAIL | COMS_FAIL));
    return in;
}

// The throttle for this cycle: the stick, limited by the battery and, while landing, by a ceiling.
// The ceiling starts at the throttle in use when the failsafe tripped, so the pilot can lower the
// throttle but never raise it, and it then comes down on its own (landing_ceiling_step).
static float limit_throttle(const struct flight_inputs_t *in, int64_t now, float dt,
                            const struct flight_cfg_t *cfg)
{
    static uint8_t landingActive = 0;
    static float landingCeiling = 0.0f;
    static int64_t landingStartUs = 0;

    float throttle = battery_throttle_limit(remoteIn.throttle, in->battery, cfg);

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

// One pass of the rate/angle controllers for the current mode, then out to the ESCs. While
// landing, the sticks are ignored: the target is level, with no yaw, whatever mode the pilot is in.
static void run_controllers(const struct flight_inputs_t *in, float throttle, float dt,
                            const struct flight_cfg_t *cfg)
{
    static enum flight_mode_t lastMode = ACRO;

    enum flight_mode_t mode = in->landing ? STABILISE : in->mode;

    // Start from a clean slate when the flight mode changes
    if (mode != lastMode) {
        reset_controllers();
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
                mapf(remoteIn.pitch, -cfg->maxRate, cfg->maxRate, -cfg->maxAngle, cfg->maxAngle);
            rollAngleSetpoint =
                mapf(remoteIn.roll, -cfg->maxRate, cfg->maxRate, -cfg->maxAngle, cfg->maxAngle);
        }

        pitchRateSetpoint =
            pid_update(&anglePid, &pidAngle.pitch, pitchAngleSetpoint, attitude.pitchAngle, dt);
        rollRateSetpoint =
            pid_update(&anglePid, &pidAngle.roll, rollAngleSetpoint, attitude.rollAngle, dt);
    } else {
        // RATE MODE: Direct rate control
        pitchRateSetpoint = remoteIn.pitch;
        rollRateSetpoint = remoteIn.roll;
    }

    // Yaw is still direct rate control in all control modes
    float yawRateSetpoint = in->landing ? 0.0f : remoteIn.yaw;

    // Each axis may only move a motor by MAX_MOTOR_ADJUSTMENT, so a bad
    // gain can't swing the motors across their whole range
    outputPID.pitch_pid = limit_authority(
        pid_update(&ratePid, &pidRate.pitch, pitchRateSetpoint, attitude.pitchRate, dt));
    outputPID.roll_pid = limit_authority(
        pid_update(&ratePid, &pidRate.roll, rollRateSetpoint, attitude.rollRate, dt));
    outputPID.yaw_pid =
        limit_authority(pid_update(&rateZPid, &pidRate.yaw, yawRateSetpoint, attitude.yawRate, dt));

    update_escs(throttle, cfg);
}

// Main PID task loop: runs once per IMU sample. Each cycle picks up config changes, filters the
// gyro, checks the angle limits and failsafes, then (if armed and the stick is up) runs the
// controllers and updates the ESCs.
static void pid_control(void *pvParams)
{
    ARG_UNUSED(pvParams);

    // The IMU task creates its queue asynchronously
    while (!imuQueue) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    struct flight_cfg_t cfg;
    load_config(&cfg);
    reset_controllers();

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

        // Pick up any config/gain changes made by the input task
        if (atomic_exchange(&cfgDirty, false)) {
            load_config(&cfg);
        }

        if (atomic_exchange(&gainsDirty, false)) {
            reset_controllers();
        }

        filter_rates(&sample, cfg.gyroAlpha);
        attitude = sample;

        if (check_upset(&cfg)) {
            continue;
        }

        struct flight_inputs_t in = update_failsafes(now, &cfg);
        float throttle = limit_throttle(&in, now, dt, &cfg);

        // Only run control if armed and the stick is up. Sitting on the ground must not
        // accumulate any controller state.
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

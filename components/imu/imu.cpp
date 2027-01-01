/*
 *****************************************************************************
 * File: imu.cpp
 * Author: Jack Cairns
 * Date: 20-11-2025
 * Brief: BNO08x IMU task: configures the sensor and queues orientation/rate samples.
 *****************************************************************************
 */

#include "imu.h"

#include "BNO08x.hpp"

#include <freertos/queue.h>
#include <math.h>

// #define PROTO_BOARD_

#define REPORT_FREQUENCY 2500UL // 2.5ms between readings
#define IMU_SPI_SPEED_HZ 2000000UL

// Length 1: imuQueue is a "latest sample" mailbox (see xQueueOverwrite below),
// so the control loop can never read stale attitude data.
#define IMU_QUEUE_LEN  1
#define IMU_STACK_SIZE (configMINIMAL_STACK_SIZE * 2)
#define IMU_PRIORITY   (tskIDLE_PRIORITY + 4)

#define RAD_2_DEG(x) ((float)(180.0f / M_PI) * (x))

#define TAG "IMU"

QueueHandle_t imuQueue = NULL;

// Created by imu_init(), once the wiring is known
static BNO08x *imu = nullptr;

/**
 * @brief Callback run by the BNO08x driver when a new rotation-vector report is ready.
 *
 * Reads the latest report and publishes it as the newest sample in imuQueue, replacing any sample
 * the control loop has not consumed yet.
 */
static void imu_data_callback(void)
{
    struct imu_packet_t packet;

    // With the sensor as mounted
    bno08x_ang_vel_t velocity = imu->rpt.rv_gyro_integrated.get_vel();
    bno08x_euler_angle_t euler = imu->rpt.rv_gyro_integrated.get_euler(true);
#ifdef PROTO_BOARD_
    // Below is the Proto-Board mounting positions
    // X-axis -> Pitch (angle and rate), NEGATED: the sensor reads the front tipping down
    //           as negative, but the motor mixer treats positive pitch as front down
    //           (rear motors faster). Without the minus sign the pitch loop has positive
    //           feedback and any forward lean grows. Positive pitch = front DOWN.
    // Y-axis -> Roll  (angle and rate): positive = right side down, matching the mixer
    // Z-axis -> Yaw
    packet.pitchRate = -RAD_2_DEG(velocity.x);
    packet.rollRate = RAD_2_DEG(velocity.y);
    packet.yawRate = RAD_2_DEG(velocity.z);
    packet.pitchAngle = -euler.x;
    packet.rollAngle = euler.y;
    packet.yawAngle = euler.z;
#else
    // PCB Mounting
    // X-Axis -> Roll
    // Y-Axis -> Pitch
    // Z-Axis -> Yaw
    packet.pitchRate = RAD_2_DEG(velocity.y);
    packet.rollRate = RAD_2_DEG(velocity.x);
    packet.yawRate = RAD_2_DEG(velocity.z);
    packet.pitchAngle = euler.y;
    packet.rollAngle = euler.x;
    packet.yawAngle = euler.z;
#endif

    // Replace whatever sample is waiting - only the newest one is useful
    xQueueOverwrite(imuQueue, &packet);
}

/**
 * @brief One-shot setup task for the IMU.
 *
 * Creates imuQueue, initialises the BNO08x, enables its gyro-integrated rotation vector report and
 * registers imu_data_callback(). The task then ends.
 *
 * @param pvParameters Unused task argument.
 */
static void bno08x_task(void *pvParameters)
{
    imuQueue = xQueueCreate(IMU_QUEUE_LEN, sizeof(struct imu_packet_t));
    if (!imuQueue) {
        ESP_LOGE(TAG, "Imu Queue failed init");
        vTaskDelete(NULL);
    }

    if (!imu->initialize()) {
        ESP_LOGE(TAG, "Imu failed hardware init");
        vTaskDelete(NULL);
    }

    ESP_LOGI(TAG, "Imu Device Initialised");
    // Enable the gyro-integrated rotation vector (angle + rate in one report)
    imu->rpt.rv_gyro_integrated.enable(REPORT_FREQUENCY);
    ESP_LOGI(TAG, "Reports enabled");

    // Register a callback function
    imu->register_cb([]() { imu_data_callback(); });
    ESP_LOGI(TAG, "Callback registered");

    ESP_LOGI(TAG, "Imu setup complete - Task deleted");
    vTaskDelete(NULL);
}

esp_err_t imu_init(const struct imu_pins_t *pins)
{
    // Passing a config here overrides the pin settings in menuconfig
    bno08x_config_t config(pins->host, pins->mosi, pins->miso, pins->sclk, pins->cs, pins->intr,
                           pins->rst, IMU_SPI_SPEED_HZ);
    imu = new BNO08x(config); // No hardware access until initialize()

    BaseType_t err = xTaskCreate(bno08x_task, "IMU Task", IMU_STACK_SIZE, NULL, IMU_PRIORITY, NULL);
    return (err == pdPASS) ? ESP_OK : ESP_FAIL;
}

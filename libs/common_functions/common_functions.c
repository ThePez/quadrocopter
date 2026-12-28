/*
 *****************************************************************************
 * File: common_functions.c
 * Author: Jack Cairns
 * Brief: ESP32 and ESP32-S3 compatible common functions
 *****************************************************************************
 */

#include "common_functions.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"

#define TAG "COMMON"

static uint8_t spiVBusInitialised = 0;
static uint8_t spiHBusInitialised = 0;

SemaphoreHandle_t spiHMutex = NULL;
SemaphoreHandle_t spiVMutex = NULL;

esp_err_t spi_bus_setup(spi_host_device_t host, const struct spi_pins_t *pins)
{
    if (host != VSPI_HOST_COMPAT && host != HSPI_HOST_COMPAT) {
        return ESP_ERR_INVALID_ARG;
    }

    if ((host == VSPI_HOST_COMPAT && spiVBusInitialised) ||
        (host == HSPI_HOST_COMPAT && spiHBusInitialised)) {
        return ESP_OK; // Already set up by an earlier call
    }

    spi_bus_config_t busConfig = {
        .miso_io_num = pins->miso,
        .mosi_io_num = pins->mosi,
        .sclk_io_num = pins->clk,
        .quadhd_io_num = -1,
        .quadwp_io_num = -1,
    };

    esp_err_t err = spi_bus_initialize(host, &busConfig, SPI_DMA_CH_AUTO);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SPI host %d already setup.", host);
        err = ESP_OK;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI host setup failed");
        return err;
    }

    SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
    if (mutex == NULL) {
        ESP_LOGE(TAG, "SPI mutex creation failed");
        return ESP_ERR_NO_MEM;
    }

    // Only marked as set up once the mutex exists, so a failed call can be retried
    if (host == HSPI_HOST_COMPAT) {
        spiHMutex = mutex;
        spiHBusInitialised = 1;
    } else {
        spiVMutex = mutex;
        spiVBusInitialised = 1;
    }

    return err;
}

esp_err_t print_task_stats(void)
{
    uint16_t numTasks = uxTaskGetNumberOfTasks();
    uint16_t bufferLength = numTasks * 50;
    char *taskListBuffer = pvPortMalloc(bufferLength * sizeof(char));
    if (taskListBuffer == NULL) {
        return ESP_FAIL; // Malloc Failed
    }

    vTaskList(taskListBuffer);
    printf("\r\nTask          State  Priority   Stack\tID\r\n");
    printf("=============================================\r\n");
    printf("%s\r\n", taskListBuffer);
    // Free memory
    vPortFree(taskListBuffer);
    return ESP_OK;
}

inline float mapf(float x, float in_min, float in_max, float out_min, float out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

inline float constrainf(float value, float min, float max)
{
    return (value > max) ? max : (value < min) ? min : value;
}

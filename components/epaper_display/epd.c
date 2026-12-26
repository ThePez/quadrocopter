/*
 ******************************************************************************
 * File: epaper.c
 * Author: Jack Cairns
 * Date: 24062025
 * Brief:
 * REFERENCE: None
 ******************************************************************************
 */

#include "epd.h"
#include "epd_font.h"
#include "epd_luts.h"

#include "common_functions.h"

#include <driver/gpio.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <stdio.h>
#include <string.h>

#define TAG "EPD"

#define EPD_STACK_SIZE (2 * configMINIMAL_STACK_SIZE)
#define EPD_PRIORITY   (1 + tskIDLE_PRIORITY)

#define EPD_REFRESH     pdMS_TO_TICKS(5000) // 5 s
#define EPD_RST_DELAY   pdMS_TO_TICKS(20)   // 20 ms
#define EPD_PWR_DELAY   pdMS_TO_TICKS(20)   // 20 ms
#define EPD_BUSY_TIMOUT pdMS_TO_TICKS(5000) // 5 s

// Longest transfer made while holding the SPI mutex
#define EPD_SPI_CHUNK 250 // ~2ms

// EPD Commands
#define PANEL_SETTING              0x00
#define POWER_SETTING              0x01
#define POWER_OFF                  0x02
#define POWER_OFF_SEQUENCE_SETTING 0x03
#define POWER_ON                   0x04
#define POWER_ON_MEASURE           0x05
#define BOOSTER_SOFT_START         0x06
#define DEEP_SLEEP                 0x07
#define DISPLAY_START_TRANS_1      0x10
#define DATA_STOP                  0x11
#define DISPLAY_REFRESH            0x12
#define DISPLAY_START_TRANS_2      0x13
#define AUTO_SEQUENCE              0x17
#define VCOM_LUT                   0x20
#define W2W_LUT                    0x21
#define B2W_LUT                    0x22
#define W2B_LUT                    0x23
#define B2B_LUT                    0x24
#define LUT_OPTION                 0x2A
#define PLL_CONTROL                0x30
#define TEMP_SENSOR_CALIBRATION    0x40
#define TEMP_SENSOR_SELECTION      0x41
#define TEMP_SENSOR_WRITE          0x42
#define TEMP_SENSOR_READ           0x43
#define PANEL_BREAK_CHECK          0x44
#define VCOM_DATA_INTERVAL_SETTING 0x50
#define LOWER_POWER_DETECTION      0x51
#define TCON_SETTING               0x60
#define RESOLUTION_SETTING         0x61
#define GATE_SOURCE_START_SETTING  0x65
#define REVISION                   0x70
#define GET_STATUS                 0x71
#define CYCLIC_REDUNDANCY_CHECK    0x72
#define AUTO_MEASUREMENT_VCOM      0x80
#define READ_VCOM_VALUE            0x81
#define VCOM_DC_SETTING            0x82
#define PARTIAL_WINDOW             0x90
#define PARTIAL_IN                 0x91
#define PARTIAL_OUT                0x92
#define PROGRAM_MODE               0xA0
#define ACTIVE_PROGRAMMING         0xA1
#define READ_OTP                   0xA2
#define CASCADE_SETTING            0xE0
#define POWER_SAVING               0xE3
#define LVD_VOLTAGE_SELECT         0xE4
#define FORCE_TEMPERATURE          0xE5

struct screenFrame {
    uint8_t dirty;
    uint8_t buffer[EPD_BUFFER_SIZE];
    SemaphoreHandle_t mutex;
};

static struct screenFrame frame = {0};
static uint8_t txBuffer[EPD_BUFFER_SIZE];

static SemaphoreHandle_t idleSemaphore = NULL;
static TaskHandle_t epdTaskHandle = NULL;

// SPI handle
static spi_device_handle_t epdSpiHandle = NULL;
static SemaphoreHandle_t spiMutex = NULL;

struct epd_init_sequence_step {
    uint8_t command;
    uint8_t length;
    uint8_t data[5]; // longest length is 5
};

const struct epd_init_sequence_step initSteps[] = {
    // Need to adjust these based on how the accelerometer actually reads things
    // You can change the scanning direction, FF -> FB F3 F7 to rotate and flip left and right and
    // up and down
    // 0xFF = Scan up	 & shift fight
    // 0xFB = Scan up	 & shift left
    // 0xF3 = Scan down  & shift left
    // 0xF7 = Scan down  & shift right
    {PANEL_SETTING, 1, {0xFF}},
    {POWER_SETTING, 5, {0x03, 0x00, 0x3F, 0x3F, 0x03}},
    {POWER_OFF_SEQUENCE_SETTING, 1, {0x00}},
    {BOOSTER_SOFT_START, 3, {0x27, 0x27, 0x2F}},
    {PLL_CONTROL, 1, {0x09}},
    {TCON_SETTING, 1, {0x22}},
    {VCOM_DC_SETTING, 1, {0x00}},
    {POWER_SAVING, 1, {0x00}},
    {TEMP_SENSOR_SELECTION, 1, {0x00}},
    {RESOLUTION_SETTING, 3, {0x80, 0x00, 0xFA}},
    {GATE_SOURCE_START_SETTING, 3, {0x00, 0x00, 0x00}},
    {VCOM_DATA_INTERVAL_SETTING, 1, {0xB7}}};

static void IRAM_ATTR epd_busy_isr(void *args)
{
    ARG_UNUSED(args);
    BaseType_t isWoken = pdFALSE;
    xSemaphoreGiveFromISR(idleSemaphore, &isWoken);
    portYIELD_FROM_ISR(isWoken);
}

static esp_err_t epd_spi_write(uint8_t dc, const uint8_t *data, size_t len)
{
    while (len > 0) {
        size_t chunk = (len > EPD_SPI_CHUNK) ? EPD_SPI_CHUNK : len;
        spi_transaction_t transaction = {.length = chunk * 8, .tx_buffer = data};

        xSemaphoreTake(spiMutex, portMAX_DELAY);
        gpio_set_level(EPD_DC, dc);
        gpio_set_level(EPD_CS, 0);
        esp_err_t err = spi_device_transmit(epdSpiHandle, &transaction);
        gpio_set_level(EPD_CS, 1);
        xSemaphoreGive(spiMutex);
        CHECK_ERR(err, "SPI write failed");

        len -= chunk;
        data += chunk;
    }

    return ESP_OK;
}

static esp_err_t epd_send(uint8_t command, const uint8_t *data, size_t len)
{
    CHECK_ERR_NO_LOG(epd_spi_write(0, &command, sizeof(command)));
    return epd_spi_write(1, data, len);
}

static void epd_power_down(void)
{
    gpio_intr_disable(EPD_BUSY);
    gpio_set_level(EPD_CS, 0);
    gpio_set_level(EPD_DC, 0);
    gpio_set_level(EPD_RST, 0);
    gpio_set_level(EPD_PWR, 0);
}

static esp_err_t epd_power_up(void)
{
    // Turn power on
    gpio_set_level(EPD_PWR, 1);
    gpio_set_level(EPD_CS, 1);
    vTaskDelay(EPD_PWR_DELAY);

    // Reset the device
    gpio_set_level(EPD_RST, 1);
    vTaskDelay(EPD_RST_DELAY);
    gpio_set_level(EPD_RST, 0);
    vTaskDelay(EPD_RST_DELAY);
    gpio_set_level(EPD_RST, 1);
    vTaskDelay(EPD_RST_DELAY);

    CHECK_ERR(gpio_intr_enable(EPD_BUSY), "BUSY interrupt enable failed");
    for (uint8_t i = 0; i < sizeof(initSteps) / sizeof(initSteps[0]); i++) {
        CHECK_ERR(epd_send(initSteps[i].command, initSteps[i].data, initSteps[i].length),
                  "Init sequence %d failed", i);
    }

    return ESP_OK;
}

static esp_err_t epd_load_luts(void)
{
    static uint8_t lutBuffer[EPD_LUT_SIZE] = {0};
    for (uint8_t i = 0; i < sizeof(luts) / sizeof(luts[0]); i++) {
        memcpy(lutBuffer, luts[i].data, sizeof(luts[i].data));
        CHECK_ERR_NO_LOG(epd_send(luts[i].command, lutBuffer, sizeof(lutBuffer)));
    }

    return ESP_OK;
}

static esp_err_t epd_update(void)
{
    const uint8_t data = 0xA5;
    // Send new data
    CHECK_ERR_NO_LOG(epd_send(DISPLAY_START_TRANS_2, txBuffer, sizeof(txBuffer)));
    // Send Global luts
    CHECK_ERR_NO_LOG(epd_load_luts());
    // Discard the edge BUSY gave when coming out of reset
    xSemaphoreTake(idleSemaphore, 0);
    // Run auto sequence to refresh
    CHECK_ERR_NO_LOG(epd_send(AUTO_SEQUENCE, &data, 1));
    // Wait for BUSY isr
    if (xSemaphoreTake(idleSemaphore, EPD_BUSY_TIMOUT) != pdTRUE) {
        // Screen took longer then 5 seconds to finish...
        ESP_LOGW(TAG, "Screen update timout");
        return ESP_ERR_TIMEOUT;
    }

    // Send deep sleep
    return epd_send(DEEP_SLEEP, &data, 1);
}

static esp_err_t epd_refresh(void)
{
    esp_err_t err = epd_power_up();
    if (err == ESP_OK) {
        err = epd_update();
    }

    epd_power_down();
    return err;
}

/**
 * @brief Copies one glyph into the frame buffer. frame.mutex must be held.
 *
 * The panel is addressed one pixel column at a time, with byte 0 at the bottom of the screen.
 * Marks the frame dirty only if a byte changes. Cells off the grid are ignored.
 *
 * @param col    Grid column.
 * @param row    Grid row.
 * @param glyph  The glyph's pixel columns.
 * @param invert 1 to swap black and white, otherwise 0.
 */
static void epd_put_glyph(uint8_t col, uint8_t row, const uint8_t glyph[6], uint8_t invert)
{
    if (col >= EPD_COLS || row >= EPD_ROWS) {
        return;
    }

    for (uint8_t i = 0; i < sizeof(asciiFontTable[0]); i++) {
        size_t x = (col * sizeof(asciiFontTable[0])) + i;
        size_t index = (x * EPD_SOURCE_BYTES) + (EPD_ROWS - 1 - row);
        uint8_t value = glyph[i] ^ (invert ? 0xFF : 0x00);

        if (frame.buffer[index] != value) {
            frame.buffer[index] = value;
            frame.dirty = 1;
        }
    }
}

void epd_draw_text(uint8_t col, uint8_t row, const char *text, uint8_t invert)
{
    if (!frame.mutex || !text) {
        return;
    }

    xSemaphoreTake(frame.mutex, portMAX_DELAY);
    for (uint16_t x = col; x < EPD_COLS && *text != '\0'; x++, text++) {
        uint8_t c = (uint8_t)*text;
        epd_put_glyph(x, row, asciiFontTable[(c > '~') ? ' ' : c], invert);
    }
    xSemaphoreGive(frame.mutex);
}

void epd_clear_area(uint8_t col, uint8_t row, uint8_t width)
{
    if (!frame.mutex) {
        return;
    }

    xSemaphoreTake(frame.mutex, portMAX_DELAY);
    for (uint16_t x = col; x < col + width && x < EPD_COLS; x++) {
        epd_put_glyph(x, row, asciiFontTable[' '], 0);
    }
    xSemaphoreGive(frame.mutex);
}

void epd_draw_link_icon(uint8_t col, uint8_t row, uint8_t connected)
{
    if (!frame.mutex) {
        return;
    }

    uint8_t glyph = connected ? FONT_ICON_CONNECTED : FONT_ICON_DISCONNECTED;

    xSemaphoreTake(frame.mutex, portMAX_DELAY);
    // The icon glyphs are stored column by column, bottom to top
    for (uint8_t x = 0; x < EPD_ICON_SIZE; x++) {
        for (uint8_t y = 0; y < EPD_ICON_SIZE; y++) {
            epd_put_glyph(col + x, row + (EPD_ICON_SIZE - 1 - y), icons[glyph++], 0);
        }
    }
    xSemaphoreGive(frame.mutex);
}

void epd_request_refresh(void)
{
    if (epdTaskHandle) {
        xTaskNotifyGive(epdTaskHandle);
    }
}

static esp_err_t epd_hardware_init(spi_host_device_t spiBus)
{
    spiMutex = (spiBus == VSPI_HOST) ? spiVMutex : spiHMutex;
    if (!spiMutex) {
        ESP_LOGE(TAG, "SPI bus has not been set up");
        return ESP_ERR_INVALID_STATE;
    }

    gpio_config_t pins = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1UL << EPD_CS | (1UL << EPD_DC) | (1UL << EPD_RST) | (1UL << EPD_PWR))};

    CHECK_ERR(gpio_config(&pins), "Output pins setup failed");

    // Busy pin
    pins.mode = GPIO_MODE_INPUT;
    pins.pin_bit_mask = (1UL << EPD_BUSY);
    pins.pull_down_en = GPIO_PULLDOWN_ENABLE;
    pins.intr_type = GPIO_INTR_POSEDGE;
    CHECK_ERR(gpio_config(&pins), "Input pin setup failed");

    // Turn the screen off now
    epd_power_down();

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        CHECK_ERR(err, "ISR install service failed");
    }

    CHECK_ERR(gpio_isr_handler_add(EPD_BUSY, epd_busy_isr, NULL), "ISR handler add failed");

    spi_device_interface_config_t config = {.clock_speed_hz = 1000000,
                                            .mode = 0,
                                            .spics_io_num = -1, // CS manually controlled
                                            .queue_size = 1};
    CHECK_ERR(spi_bus_add_device(spiBus, &config, &epdSpiHandle), "SPI bus add failed");

    return ESP_OK;
}

static void epd_task(void *pvArgs)
{
    ARG_UNUSED(pvArgs);

    while (1) {
        // Wait for a 5s timer or a manual refresh request
        ulTaskNotifyTake(pdTRUE, EPD_REFRESH);

        // Take buffer mutex
        xSemaphoreTake(frame.mutex, portMAX_DELAY);
        if (!frame.dirty) {
            // Buffer matches current screen
            xSemaphoreGive(frame.mutex);
            continue;
        }

        // Copy the next frame into the buffer
        memcpy(txBuffer, frame.buffer, sizeof(txBuffer));
        frame.dirty = 0;
        xSemaphoreGive(frame.mutex);

        if (epd_refresh() != ESP_OK) {
            // Refresh failed, try again on next frame
            xSemaphoreTake(frame.mutex, portMAX_DELAY);
            frame.dirty = 1;
            xSemaphoreGive(frame.mutex);
        }
    }
}

esp_err_t epd_task_init(spi_host_device_t spiBus)
{
    switch (spiBus) {
    case VSPI_HOST:
    case HSPI_HOST:
        // These are the valid options
        break;
    default:
        ESP_LOGE(TAG, "Invalid SPI Host bus");
        return ESP_ERR_INVALID_ARG;
    }

    // The semaphores must exist before the BUSY interrupt is hooked up
    frame.mutex = xSemaphoreCreateMutex();
    idleSemaphore = xSemaphoreCreateBinary();
    if (!frame.mutex || !idleSemaphore) {
        return ESP_ERR_NO_MEM;
    }

    CHECK_ERR_NO_LOG(epd_hardware_init(spiBus));

    // Start with a white screen, sent on the first refresh
    memset(frame.buffer, 0xFF, sizeof(frame.buffer));
    frame.dirty = 1;

    BaseType_t result = xTaskCreate((void *)&epd_task, "EPDTask", EPD_STACK_SIZE, NULL,
                                    EPD_PRIORITY, &epdTaskHandle);
    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

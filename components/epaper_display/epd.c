/*
 ******************************************************************************
 * File: epd.c
 * Author: Jack Cairns
 * Date: 27-12-2026
 * Brief: Driver task for the ER-EPM0213-2 e-paper module (UC8251 controller).
 *        Tasks draw into a shared frame buffer, which is sent to the panel 
 *        every 5 s or on request, if it has changed. The panel stays
 *        powered and deep sleeps between refreshes, and BUSY is interrupt driven.
 ******************************************************************************
 */

#include "epd.h"
#include "epd_registers.h"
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

struct screenFrame {
    uint8_t dirty;
    uint8_t buffer[EPD_BUFFER_SIZE];
    SemaphoreHandle_t mutex;
};

static struct screenFrame frame = {0};
static uint8_t txBuffer[EPD_BUFFER_SIZE];

static SemaphoreHandle_t idleSemaphore = NULL;
static TaskHandle_t epdTaskHandle = NULL;

// Panel GPIOs, copied from epd_task_init()
static struct epd_pins_t epdPins;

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
        gpio_set_level(epdPins.dc, dc);
        gpio_set_level(epdPins.cs, 0);
        esp_err_t err = spi_device_transmit(epdSpiHandle, &transaction);
        gpio_set_level(epdPins.cs, 1);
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

static void epd_release(void)
{
    gpio_intr_disable(epdPins.busy);
    // Remove any remaining interrupt calls
    xSemaphoreTake(idleSemaphore, 0);

    // The supply stays on: an unpowered panel clamps the SPI lines it shares with the MCP3208
    gpio_set_level(epdPins.cs, 1);
    gpio_set_level(epdPins.dc, 0);
    gpio_set_level(epdPins.rst, 1);
}

static esp_err_t epd_power_up(void)
{
    // Reset the device, which also wakes it from deep sleep
    gpio_set_level(epdPins.rst, 1);
    vTaskDelay(EPD_RST_DELAY);
    gpio_set_level(epdPins.rst, 0);
    vTaskDelay(EPD_RST_DELAY);
    gpio_set_level(epdPins.rst, 1);
    vTaskDelay(EPD_RST_DELAY);

    CHECK_ERR(gpio_intr_enable(epdPins.busy), "BUSY interrupt enable failed");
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
    // Discard the edge BUSY gave when coming out of reset
    xSemaphoreTake(idleSemaphore, 0);

    const uint8_t data = 0xA5;
    // Send new data
    CHECK_ERR_NO_LOG(epd_send(DISPLAY_START_TRANS_2, txBuffer, sizeof(txBuffer)));
    // Send Global luts
    CHECK_ERR_NO_LOG(epd_load_luts());
    // Run auto sequence to refresh
    CHECK_ERR_NO_LOG(epd_send(AUTO_SEQUENCE, &data, sizeof(data)));
    // Wait for BUSY isr
    if (xSemaphoreTake(idleSemaphore, EPD_BUSY_TIMOUT) != pdTRUE) {
        // Screen took longer then 5 seconds to finish...
        ESP_LOGW(TAG, "Screen update timout");
        return ESP_ERR_TIMEOUT;
    }

    // Send deep sleep
    return epd_send(DEEP_SLEEP, &data, sizeof(data));
}

static esp_err_t epd_refresh(void)
{
    esp_err_t err = epd_power_up();
    if (err == ESP_OK) {
        err = epd_update();
    }

    epd_release();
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
    spiMutex = (spiBus == VSPI_HOST_COMPAT) ? spiVMutex : spiHMutex;
    if (!spiMutex) {
        ESP_LOGE(TAG, "SPI bus has not been set up");
        return ESP_ERR_INVALID_STATE;
    }

    gpio_config_t outputs = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << epdPins.cs) | (1ULL << epdPins.dc) |
                        (1ULL << epdPins.rst) | (1ULL << epdPins.pwr)};
    CHECK_ERR(gpio_config(&outputs), "Output pins setup failed");

    // Busy pin
    gpio_config_t inputs = {.mode = GPIO_MODE_INPUT,
                            .pull_down_en = GPIO_PULLDOWN_ENABLE,
                            .intr_type = GPIO_INTR_POSEDGE,
                            .pin_bit_mask = (1ULL << epdPins.busy)};
    CHECK_ERR(gpio_config(&inputs), "Input pin setup failed");

    // Power the panel now, before anything else uses the shared SPI bus
    gpio_set_level(epdPins.cs, 1);
    gpio_set_level(epdPins.rst, 1);
    gpio_set_level(epdPins.pwr, 1);
    vTaskDelay(EPD_PWR_DELAY);

    // ISR service may have already been setup
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        CHECK_ERR(err, "ISR install service failed");
    }

    // Add handler for BUSY ISR
    CHECK_ERR(gpio_isr_handler_add(epdPins.busy, epd_busy_isr, NULL), "ISR handler add failed");

    // Configure the SPI now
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

esp_err_t epd_task_init(spi_host_device_t spiBus, const struct epd_pins_t *pins)
{
    switch (spiBus) {
    case VSPI_HOST_COMPAT:
    case HSPI_HOST_COMPAT:
        // These are the valid options
        break;
    default:
        ESP_LOGE(TAG, "Invalid SPI Host bus");
        return ESP_ERR_INVALID_ARG;
    }

    epdPins = *pins;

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

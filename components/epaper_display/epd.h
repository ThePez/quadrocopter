/*
 ******************************************************************************
 * File: epd.h
 * Author: Jack Cairns
 * Date: 27-12-2026
 * Brief: Public interface for the e-paper display on the remote. Holds the pin
 *        map type and screen dimensions, and declares the calls other tasks
 *        use to start the driver, draw on the text grid and request a refresh.
 ******************************************************************************
 */

#ifndef EPD_H_
#define EPD_H_

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_err.h>

#include <stdint.h>

// GPIOs wired to the panel
struct epd_pins_t {
    gpio_num_t cs;
    gpio_num_t dc;
    gpio_num_t rst;
    gpio_num_t busy;
    gpio_num_t pwr; // Load switch for the panel supply, active high
};

// Text grid. Each cell is 6 pixels wide and 8 high. Row 0 is the top of the screen.
#define EPD_COLS      41
#define EPD_ROWS      15 // Only 122 of the 128 source pixels are visible
#define EPD_ICON_SIZE 3 // The link icon is 3 x 3 cells

// E-Paper screen pixels
#define EPD_SOURCE_PIXEL 128 // pixel per column
#define EPD_SOURCE_BYTES 16  // Bytes per pixel column
#define EPD_GATE_PIXEL   250 // pixel per row
#define EPD_GATE_BYTES   32  // 31.25 Bytes per pixel row

#define EPD_BUFFER_SIZE 4000
#define EPD_LUT_SIZE    56

/**
 * @brief Sets up the panel's pins and SPI device and starts the display task.
 *
 * @param spiBus SPI host the panel is on. It must already be set up with spi_bus_setup().
 * @param pins   GPIOs wired to the panel. The driver keeps its own copy.
 * @return ESP_OK on success, or an error code from the first step that failed.
 */
esp_err_t epd_task_init(spi_host_device_t spiBus, const struct epd_pins_t *pins);

/**
 * @brief Draws a string into the frame buffer. It shows on the next refresh.
 *
 * Text is clipped at the right-hand edge. Characters above '~' are drawn as spaces.
 *
 * @param col    Column of the first character, 0 to EPD_COLS - 1.
 * @param row    Row, 0 to EPD_ROWS - 1.
 * @param text   Null-terminated string.
 * @param invert 1 for white text on black, 0 for black on white.
 */
void epd_draw_text(uint8_t col, uint8_t row, const char *text, uint8_t invert);

/**
 * @brief Blanks part of one row.
 *
 * @param col   First column to blank.
 * @param row   Row to blank.
 * @param width Number of cells.
 */
void epd_clear_area(uint8_t col, uint8_t row, uint8_t width);

/**
 * @brief Draws the connected or disconnected chain icon, EPD_ICON_SIZE cells square.
 *
 * @param col       Left column of the icon.
 * @param row       Top row of the icon.
 * @param connected 1 for the joined chain, 0 for the broken one.
 */
void epd_draw_link_icon(uint8_t col, uint8_t row, uint8_t connected);

/**
 * @brief Asks the display task to refresh now instead of at its next period.
 *
 * Nothing is sent to the panel if the buffer has not changed.
 */
void epd_request_refresh(void);

#endif /* EPD_H_ */

/*
 *****************************************************************************
 * File: platform.h
 * Author: Jack Cairns
 * Date: 27-12-2026
 * Brief: Board description for the remote PCB: every pin the firmware uses.
 *****************************************************************************
 */

#ifndef PLATFORM_H_
#define PLATFORM_H_

// SPI bus shared by the MCP3208 and the e-paper display (VSPI)
#define PIN_SPI_MISO 19
#define PIN_SPI_MOSI 23
#define PIN_SPI_CLK  18

// SPI Host
#define BOARD_SPI_HOST VSPI_HOST

// MCP3208 ADC
#define PIN_MCP_CS 22

// E-paper display
#define PIN_EPD_CS   13
#define PIN_EPD_DC   17
#define PIN_EPD_RST  21
#define PIN_EPD_BUSY 27
#define PIN_EPD_PWR  4

// Joystick Buttons
#define PIN_SHUTOFF_BUTTON 32 // Joy 1
#define PIN_MODE_BUTTON    16 // Joy 2

// LEDs
#define PIN_LOW_BAT_LED 25
#define PIN_MODE_LED    26

#endif

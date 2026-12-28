/*
 *****************************************************************************
 * File: platform.h
 * Author: Jack Cairns
 * Date: 27-12-2026
 * Brief: Board description for the drone: every pin the firmware uses.
 *****************************************************************************
 */

#ifndef PLATFORM_H_
#define PLATFORM_H_

// Motor/ESC signal pins
#define PIN_MOTOR_A 26 // Front left,  CW
#define PIN_MOTOR_B 27 // Rear left,   CCW
#define PIN_MOTOR_C 16 // Rear right,  CW
#define PIN_MOTOR_D 17 // Front right, CCW

// SPI bus used by BNO085
#define PIN_SPI_MISO   19
#define PIN_SPI_MOSI   23
#define PIN_SPI_CLK    18
#define BOARD_SPI_HOST VSPI_HOST

// BNO085 IMU
#define PIN_IMU_CS   22
#define PIN_IMU_INT  21
#define PIN_IMU_RST  33
#define PIN_IMU_WAKE 25

// Battery voltage sense
#define BOARD_VBAT_ADC_UNIT    ADC_UNIT_1
#define BOARD_VBAT_ADC_CHANNEL ADC_CHANNEL_7

#endif

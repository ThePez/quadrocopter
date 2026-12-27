/*
 ******************************************************************************
 * File: epd_registers.h
 * Author: Jack Cairns
 * Date: 27-12-2026
 * Brief: Command codes for the UC8251 e-paper controller.
 ******************************************************************************
 */

#ifndef EPD_REGISTERS_H_
#define EPD_REGISTERS_H_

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

#endif
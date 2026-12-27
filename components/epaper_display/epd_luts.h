/*
 ******************************************************************************
 * File: epd_luts.h
 * Author: Jack Cairns
 * Date: 27-12-2026
 * Brief: Waveform look-up tables for a full refresh, loaded into the controller
 *        before each update.
 ******************************************************************************
 */

#ifndef EPD_LUTS_H_
#define EPD_LUTS_H_

#include "epd_registers.h"

#include <stdint.h>

// LUTS: Full refresh waveform, refresh time 800ms

struct luts_t {
    uint8_t command;
    uint8_t data[8];
};

// Global Refresh Luts
static const struct luts_t luts[] = {
    {VCOM_LUT, {0x01, 0x00, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01}}, // R20
    {W2W_LUT, {0x01, 0x60, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01}},  // R21
    {B2B_LUT, {0x01, 0x90, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01}},  // R24
    {B2W_LUT, {0x01, 0x60, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01}},  // R22
    {W2B_LUT, {0x01, 0x90, 0x14, 0x14, 0x01, 0x01, 0x00, 0x01}}   // R23
};

#endif

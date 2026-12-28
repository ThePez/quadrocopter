/*
 *****************************************************************************
 * File: remote_defaults.h
 * Author: Jack Cairns
 * Date: 15-07-2026
 * Brief: Compile-time default battery and joystick calibration (also read by the GUI).
 *****************************************************************************
 */

#ifndef REMOTE_DEFAULTS_H
#define REMOTE_DEFAULTS_H

// Identity calibration (no correction)
#define JOYSTICK_CAL_MIN    0
#define JOYSTICK_CAL_CENTRE 2048
#define JOYSTICK_CAL_MAX    4095

#define VOLTAGE_CAL_MULTIPLIER 1.0

// Remote battery warnings in mV, for a single lithium cell
#define LOW_VOLTAGE      3500
#define CRITICAL_VOLTAGE 3300

// Cells in the drone's battery, for the volts per cell readout
#define DRONE_BATTERY_CELLS 4

#endif

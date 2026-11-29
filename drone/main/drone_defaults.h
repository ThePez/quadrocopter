/*
 *****************************************************************************
 * File: drone_defaults.h
 * Author: Jack Cairns
 * Date: 15-07-2026
 * Brief: Compile-time default flight limits and failsafes (also read by the GUI).
 *****************************************************************************
 */

#ifndef DRONE_DEFAULTS_H
#define DRONE_DEFAULTS_H

#define MAX_RATE   200.0 // deg/s
#define MAX_ANGLE  18.0  // deg
#define FAIL_ANGLE 60.0  // deg

#define MIN_THROTTLE 1000.0 // us
#define MAX_THROTTLE 1600.0 // us

#define FAILSAFE_TIMEOUT_US 2000000 // 2 seconds

// Gyro low-pass coefficient: 0.4 at 400 Hz is a cutoff of roughly 42 Hz (0.6 is about 95 Hz)
// (alpha = dt / (dt + 1 / (2 * pi * fc))). 1 = unfiltered, lower = smoother but laggier.
#define GYRO_FILTER_ALPHA 0.4

#define LOW_VOLTAGE      14000 // mV (Warn operator at this voltage)
#define CRITICAL_VOLTAGE 13600 // mV (min voltage the battery can be)

#endif

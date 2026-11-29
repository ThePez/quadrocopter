/*
 *****************************************************************************
 * File: pid_defaults.h
 * Author: Jack Cairns
 * Date: 11-07-2026
 * Brief: Default rate and angle PID gains (also read by the GUI).
 *****************************************************************************
 */

#ifndef PID_DEFAULTS_H
#define PID_DEFAULTS_H

#define RATE_PITCH_ROLL_KP       0.35
#define RATE_PITCH_ROLL_KI       0.3
#define RATE_PITCH_ROLL_KD       0.0
#define RATE_PITCH_ROLL_KD_ALPHA 0.35

#define RATE_YAW_KP       0.6
#define RATE_YAW_KI       0.3
#define RATE_YAW_KD       0.0
#define RATE_YAW_KD_ALPHA 1

#define ANGLE_PITCH_ROLL_KP       5.0
#define ANGLE_PITCH_ROLL_KI       0.0
#define ANGLE_PITCH_ROLL_KD       0.0
#define ANGLE_PITCH_ROLL_KD_ALPHA 1

#endif

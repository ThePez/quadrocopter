/*
 *****************************************************************************
 * File: util.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface for the clock and string helpers.
 *****************************************************************************
 */

#ifndef UTIL_H
#define UTIL_H

#include <stddef.h>

/**
 * @brief Reads a monotonic clock.
 *
 * Measured from the first call. Safe to call from any thread (it timestamps telemetry in the reader
 * thread).
 *
 * @return Seconds since the first call.
 */
double now_s(void);

/**
 * @brief Copies a string like strncpy, but always NUL-terminates.
 *
 * @param dst Destination buffer.
 * @param cap Size of `dst` in bytes.
 * @param src String to copy.
 */
void str_copy(char *dst, size_t cap, const char *src);

/**
 * @brief Formats the wall-clock time as "HH:MM:SS.mmm".
 *
 * @param buf Receives the text.
 * @param cap Size of `buf` in bytes (at least 16).
 */
void format_clock(char *buf, size_t cap);

#endif

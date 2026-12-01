/*
 *****************************************************************************
 * File: store.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface for the key/value tables and the defaults files.
 *****************************************************************************
 */

/*
 * Firmware defaults (#define constants read from the firmware's *_defaults.h)
 * and the GUI's own saved overrides (config-app-c/user_defaults.json, git-ignored).
 */
#ifndef STORE_H
#define STORE_H

#include <stdbool.h>
#include <stddef.h>

#define KV_NAME_MAX 48
#define KV_MAX      96

typedef struct {
    char name[KV_NAME_MAX];
    double val;
} KV;

typedef struct {
    KV items[KV_MAX];
    int n;
} KVSet;

/**
 * @brief Looks up a value by name.
 *
 * @param s        The table.
 * @param name     Name to look up.
 * @param fallback Value to return if the name is not there.
 * @return The value, or `fallback`.
 */
double kv_get(const KVSet *s, const char *name, double fallback);

/**
 * @brief Checks whether a name is in the table.
 *
 * @param s    The table.
 * @param name Name to look up.
 * @return true if it is.
 */
bool kv_has(const KVSet *s, const char *name);

/**
 * @brief Sets a value, adding the name if it is new.
 *
 * @param s    The table.
 * @param name Name to set.
 * @param val  New value.
 * @return true on success, false if the table is full.
 */
bool kv_set(KVSet *s, const char *name, double val);

/**
 * @brief Copies every value of one table into another, overwriting names that exist.
 *
 * @param dst Table to update.
 * @param src Table to copy from.
 */
void kv_merge(KVSet *dst, const KVSet *src);

/**
 * @brief Reads every `#define NAME <number>` from a C header.
 *
 * Numeric literals and references to earlier numeric macros are understood; anything else is
 * skipped.
 *
 * @param path Path of the header.
 * @param out  Table that receives the values.
 * @return 0, or -1 if the file cannot be read.
 */
int defines_load(const char *path, KVSet *out);

/* ---- user_defaults.json: { "section": { "KEY": number, ... }, ... } ---- */

#define OVERRIDE_SECTIONS_MAX 8

typedef struct {
    char name[24];
    KVSet kv;
} OverrideSection;

typedef struct {
    OverrideSection sec[OVERRIDE_SECTIONS_MAX];
    int n;
} Overrides;

/**
 * @brief Loads the saved overrides file.
 *
 * A missing file is fine and gives an empty result. A file that exists but is not the expected
 * shape returns an error, so callers do not overwrite it.
 *
 * @param o      The overrides.
 * @param path   Path of the JSON file.
 * @param err    Receives a message describing the failure.
 * @param errlen Size of `err` in bytes.
 * @return 0 on success, or -1 on error.
 */
int overrides_load(Overrides *o, const char *path, char *err, size_t errlen);

/**
 * @brief Saves the overrides to a file.
 *
 * Sections and keys are written sorted, through a temporary file that is then renamed, so a failed
 * write never damages the existing file.
 *
 * @param o      The overrides.
 * @param path   Path of the JSON file.
 * @param err    Receives a message describing the failure.
 * @param errlen Size of `err` in bytes.
 * @return 0 on success, or -1 on error.
 */
int overrides_save(const Overrides *o, const char *path, char *err, size_t errlen);

/**
 * @brief Finds a section of the overrides.
 *
 * @param o      The overrides.
 * @param name   Section name.
 * @param create true to add the section if it does not exist.
 * @return The section's table, or NULL if it is missing and not created (or there is no room).
 */
KVSet *overrides_section(Overrides *o, const char *name, bool create);

#endif

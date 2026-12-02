#pragma once

/**
 * @file cdh_settings.h
 * @brief Runtime-adjustable copies of CDH's TBD thresholds, set over the UART link.
 *
 * BENCH/TEST ONLY: part of apps/CDH/UART, never built into the flight CDH app.
 *
 * The flight code reads these thresholds as compile-time #defines in board_config.h. The UART
 * app's wrapper (cdh_uart_main.c) redefines those macros to read from this table instead, so
 * SET_SETTING changes CDH's behavior without editing any flight source.
 *
 * Values travel over the link as u16. Entries marked signed carry an int16 in two's complement.
 * Values live in RAM only: CDH's FRAM save is a stub, so nothing survives a reset.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Setting IDs (the setting_id byte of SET_SETTING). */
#define CDH_SETTING_TEMP_SAFE_MIN_C 1U  /**< signed, whole degC                        */
#define CDH_SETTING_TEMP_SAFE_MAX_C 2U  /**< signed, whole degC                        */
#define CDH_SETTING_BATTERY_SAFE_PCT 3U /**< 0..100 (no effect until battery_pct() is real) */

/**
 * @brief Set a setting from its wire value.
 * @param id    CDH_SETTING_*.
 * @param value Wire value (u16; int16 two's complement for signed settings).
 * @return 0 on success, -ENOENT for an unknown id, -ERANGE if outside the allowed range.
 */
int cdh_setting_set(uint8_t id, uint16_t value);

/**
 * @brief Current value as a plain integer (sign applied), for use in comparisons.
 * @return The value, or 0 for an unknown id.
 */
int32_t cdh_setting_get_int(uint8_t id);

/**
 * @brief Current value in wire form (u16, two's complement for signed settings).
 * @return The wire value, or 0 for an unknown id.
 */
uint16_t cdh_setting_get_wire(uint8_t id);

#ifdef __cplusplus
}
#endif

#pragma once

/**
 * @file uart_link.h
 * @brief UART command/telemetry link between the laptop (via the ESP32 bridge) and CDH.
 *
 * BENCH/TEST ONLY: part of apps/CDH/UART, never built into the flight CDH app.
 *
 * Answers PING, STATUS_REQ, SET_SETTING and STREAM_CTRL frames (see packet_link.h and
 * tools/arduino/README.md) and, when enabled, streams a status telemetry frame at a fixed
 * period. Telemetry streaming is off at start-up.
 *
 * This module has no access to CDH's private state. The caller supplies read-only callbacks.
 */

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Read-only views of CDH state, supplied by the wrapper that can see main.c's statics. */
struct uart_link_ops
{
    uint8_t (*get_mode)(void);  /**< current CDH mode, reported as the status block "state" */
    uint8_t (*get_fault)(void); /**< pending CDH fault, reported as the "error_flags" byte  */
};

/**
 * @brief Start the link: enable UART RX interrupts and start the link thread.
 * @param uart UART device wired to the ESP32. Must not be NULL.
 * @param ops  State callbacks. Must not be NULL and must stay valid forever.
 * @return 0 on success, -EINVAL for a NULL argument, -ENODEV if the UART is not ready, or a
 *         negative errno from the UART driver (for example -ENOTSUP if interrupt-driven UART
 *         is not enabled in the build).
 */
int uart_link_init(const struct device *uart, const struct uart_link_ops *ops);

#ifdef __cplusplus
}
#endif

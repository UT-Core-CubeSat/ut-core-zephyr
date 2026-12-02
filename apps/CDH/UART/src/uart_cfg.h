#pragma once

/**
 * @file uart_cfg.h
 * @brief Constants for the UART link. Kept out of CDH's board_config.h on purpose.
 *
 * BENCH/TEST ONLY: part of apps/CDH/UART, never built into the flight CDH app.
 */

#include <zephyr/devicetree.h>

/** UART wired to the ESP32 bridge: LPUART1 on PC0 (RX) / PC1 (TX), 115200 8N1 (board dts). */
#define LINK_UART_NODE DT_NODELABEL(lpuart1)

/** Priority of the link thread (same band as soh_thread; below the CAN threads). */
#define PRIO_UART_LINK 5

/** The flight STACK_SIZE of 1024 is tight for the parser plus LOG calls. */
#define UART_LINK_STACK_SIZE 2048

/** Receive ring buffer between the UART ISR and the link thread. */
#define UART_LINK_RX_BUF_SIZE 256

/** How long a response or telemetry frame may wait for the TX mutex. */
#define UART_LINK_TX_LOCK_MS 50

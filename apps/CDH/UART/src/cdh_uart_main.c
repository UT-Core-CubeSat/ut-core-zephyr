/**
 * @file cdh_uart_main.c
 * @brief Build of the flight CDH app plus the UART link. BENCH/TEST ONLY, never flown.
 *
 * Rather than editing apps/CDH/src/main.c (which would put UART code in the flight build), this
 * translation unit #includes it verbatim. That gives the UART glue below access to main.c's
 * file-local state, and lets three threshold macros be pointed at runtime settings so that
 * SET_SETTING really changes CDH behavior.
 *
 * Order matters:
 *   1. board_config.h is included first. It has #pragma once, so main.c's own include of it is
 *      then a no-op and our macro overrides survive.
 *   2. The thresholds are redefined, then main.c is included.
 *   3. The glue that needs main.c's statics comes last.
 *
 * apps/CDH/src/main.c is NOT listed in this app's CMakeLists.txt. Listing it as well would
 * define every symbol twice.
 */

#include "board_config.h"
#include "cdh_settings.h"

/* Fail the build, rather than silently ignore SET_SETTING, if board_config.h changes shape. */
#if !defined(TEMP_SAFE_MIN_C) || !defined(TEMP_SAFE_MAX_C) || !defined(BATTERY_SAFE_PCT)
#error "board_config.h no longer defines the threshold macros cdh_uart_main.c overrides"
#endif

#undef TEMP_SAFE_MIN_C
#undef TEMP_SAFE_MAX_C
#undef BATTERY_SAFE_PCT
#define TEMP_SAFE_MIN_C ((int32_t)cdh_setting_get_int(CDH_SETTING_TEMP_SAFE_MIN_C))
#define TEMP_SAFE_MAX_C ((int32_t)cdh_setting_get_int(CDH_SETTING_TEMP_SAFE_MAX_C))
#define BATTERY_SAFE_PCT ((int32_t)cdh_setting_get_int(CDH_SETTING_BATTERY_SAFE_PCT))

/* The flight CDH application, unmodified. */
#include "../../src/main.c"

/* ================= UART LINK GLUE (sees main.c's statics) ================= */

#include "uart_cfg.h"
#include "uart_link.h"

static uint8_t link_get_mode(void)
{
    return (uint8_t)current_mode;
}

static uint8_t link_get_fault(void)
{
    return (uint8_t)atomic_get(&pending_fault);
}

static const struct uart_link_ops link_ops = {
    .get_mode = link_get_mode,
    .get_fault = link_get_fault,
};

/**
 * @brief Start the link before main() runs.
 *
 * A failure is logged but never fails boot: this link is a test aid and must not stop CDH from
 * starting.
 */
static int cdh_uart_start(void)
{
    int err = uart_link_init(DEVICE_DT_GET(LINK_UART_NODE), &link_ops);

    if (err)
    {
        LOG_ERR("UART link failed to start: %d", err);
    }

    return 0;
}

SYS_INIT(cdh_uart_start, APPLICATION, 90);

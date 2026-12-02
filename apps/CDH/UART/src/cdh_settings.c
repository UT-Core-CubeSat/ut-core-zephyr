/**
 * @file cdh_settings.c
 * @brief Runtime settings table. See cdh_settings.h.
 */

#include "cdh_settings.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <zephyr/sys/atomic.h>

/* Compiled WITHOUT the macro override from cdh_uart_main.c, so these are the original defaults. */
#include "board_config.h"

struct setting
{
    uint8_t id;
    bool is_signed;
    int32_t min;
    int32_t max;
    atomic_t value;
};

static struct setting settings[] = {
    {CDH_SETTING_TEMP_SAFE_MIN_C, true, -100, 125, ATOMIC_INIT(TEMP_SAFE_MIN_C)},
    {CDH_SETTING_TEMP_SAFE_MAX_C, true, -100, 125, ATOMIC_INIT(TEMP_SAFE_MAX_C)},
    {CDH_SETTING_BATTERY_SAFE_PCT, false, 0, 100, ATOMIC_INIT(BATTERY_SAFE_PCT)},
};

static struct setting *find(uint8_t id)
{
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); i++)
    {
        if (settings[i].id == id)
        {
            return &settings[i];
        }
    }

    return NULL;
}

int cdh_setting_set(uint8_t id, uint16_t value)
{
    struct setting *s = find(id);

    if (s == NULL)
    {
        return -ENOENT;
    }

    int32_t v = s->is_signed ? (int32_t)(int16_t)value : (int32_t)value;

    if (v < s->min || v > s->max)
    {
        return -ERANGE;
    }

    atomic_set(&s->value, (atomic_val_t)v);

    return 0;
}

int32_t cdh_setting_get_int(uint8_t id)
{
    struct setting *s = find(id);

    return (s != NULL) ? (int32_t)atomic_get(&s->value) : 0;
}

uint16_t cdh_setting_get_wire(uint8_t id)
{
    return (uint16_t)cdh_setting_get_int(id);
}

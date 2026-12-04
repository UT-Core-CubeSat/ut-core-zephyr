/**
 * @file main.c
 * @brief CDH application plus a UART command/telemetry link. BENCH/TEST ONLY, never flown.
 *
 * Everything for this variant lives in this one file, like the flight CDH app. Rather than
 * editing apps/CDH/src/main.c (which would put UART code in the flight build), this translation
 * unit #includes it verbatim. That gives the UART code access to main.c's file-local state
 * (current_mode, pending_fault) and lets three threshold macros be pointed at runtime settings
 * so that SET_SETTING really changes CDH behavior.
 *
 * Layout, in order (order matters):
 *   1. Runtime settings table, built from the original board_config.h defaults.
 *   2. Threshold macro overrides, then the flight main.c.
 *   3. UART link: ISR, parser glue, commands, link thread, SYS_INIT start-up.
 *
 * Data path: UART RX interrupt -> ring buffer -> link thread -> parser -> command handler ->
 * response frame out via uart_poll_out. Only the link thread touches the parser and the
 * streaming state, so those need no locking. Frame format and parser: packet_link.[ch].
 *
 * apps/CDH/src/main.c is NOT listed in this app's CMakeLists.txt. Listing it as well would
 * define every symbol twice.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

/* board_config.h has #pragma once, so main.c's own include of it is a no-op later and our macro
 * overrides survive. */
#include "board_config.h"
#include "packet_link.h"

/* ================= RUNTIME SETTINGS ================= */

/** Setting IDs (the setting_id byte of SET_SETTING). */
#define CDH_SETTING_TEMP_SAFE_MIN_C 1U  /**< signed, whole degC                              */
#define CDH_SETTING_TEMP_SAFE_MAX_C 2U  /**< signed, whole degC                              */
#define CDH_SETTING_BATTERY_SAFE_PCT 3U /**< 0..100 (no effect until battery_pct() is real) */

/*
 * Runtime copies of CDH's TBD thresholds, set over the link. Values travel as u16; signed
 * entries carry an int16 in two's complement. RAM only: CDH's FRAM save is a stub, so nothing
 * survives a reset. The initializers below see the ORIGINAL board_config.h macros, because the
 * overrides further down have not been applied yet.
 */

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

static struct setting *find_setting(uint8_t id)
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

static int cdh_setting_set(uint8_t id, uint16_t value)
{
    struct setting *s = find_setting(id);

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

static int32_t cdh_setting_get_int(uint8_t id)
{
    struct setting *s = find_setting(id);

    return (s != NULL) ? (int32_t)atomic_get(&s->value) : 0;
}

static uint16_t cdh_setting_get_wire(uint8_t id)
{
    return (uint16_t)cdh_setting_get_int(id);
}

/* Fail the build, rather than silently ignore SET_SETTING, if board_config.h changes shape. */
#if !defined(TEMP_SAFE_MIN_C) || !defined(TEMP_SAFE_MAX_C) || !defined(BATTERY_SAFE_PCT)
#error "board_config.h no longer defines the threshold macros main.c overrides"
#endif

#undef TEMP_SAFE_MIN_C
#undef TEMP_SAFE_MAX_C
#undef BATTERY_SAFE_PCT
#define TEMP_SAFE_MIN_C ((int32_t)cdh_setting_get_int(CDH_SETTING_TEMP_SAFE_MIN_C))
#define TEMP_SAFE_MAX_C ((int32_t)cdh_setting_get_int(CDH_SETTING_TEMP_SAFE_MAX_C))
#define BATTERY_SAFE_PCT ((int32_t)cdh_setting_get_int(CDH_SETTING_BATTERY_SAFE_PCT))

/* The flight CDH application, unmodified. */
#include "../../src/main.c"

/* ================= UART LINK (sees main.c's statics) ================= */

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

/** @cond */ /* Hidden from Doxygen, or it will mistake these macro-defined objects as functions */
RING_BUF_DECLARE(rx_rb, UART_LINK_RX_BUF_SIZE);
static K_SEM_DEFINE(rx_sem, 0, 1);
static K_MUTEX_DEFINE(tx_mutex);
K_THREAD_STACK_DEFINE(link_stack, UART_LINK_STACK_SIZE);
/** @endcond */

static struct k_thread link_thread_data;

static const struct device *link_uart;

static pkt_parser_t parser;

/** Bytes the ISR could not store because the ring buffer was full. */
static atomic_t rx_dropped;

/** Total bytes dropped by the ISR since boot (rx_dropped is cleared each pass for logging). */
static atomic_t rx_dropped_total;

static uint8_t tlm_seq;

/* ------------------------------------------------------------------ */
/* CAN passthrough: capture, forwarding filter, latest-frame cache     */
/* ------------------------------------------------------------------ */

/** One captured CAN frame, queued from CDH's CAN processing thread to the link thread. */
struct can_cap
{
    uint8_t src;
    uint16_t op;
    uint32_t ts_ms; /**< CDH uptime when received */
    uint8_t len;    /**< payload bytes, 0..64 */
    uint8_t data[64];
};

/** Frames waiting for the link thread. If it falls behind, frames are dropped and counted. */
K_MSGQ_DEFINE(can_cap_q, sizeof(struct can_cap), 16, 4);
static atomic_t can_q_dropped;

/** Latest frame per (src, op), for the GET_CAN fallback. */
#define CAN_CACHE_SLOTS 16
static struct can_cap can_cache[CAN_CACHE_SLOTS];
static uint8_t can_cache_used;
static uint8_t can_cache_next_evict;

/** Forwarding filter. Link thread only. Off after every boot. */
static bool can_fwd_on;
static uint16_t can_fwd_min;
static uint16_t can_fwd_max;
static uint32_t can_fwd_count;

/*
 * Tap on CDH's CAN receive path with NO change to the flight code. UART/CMakeLists.txt passes
 * -Wl,--wrap=can_decode, so every call the flight code makes to can_decode() lands here first.
 * We copy the raw frame (before decoding, so opcodes the flight code does not know are still
 * seen), queue it for the link thread, then hand the frame to the real decoder unchanged.
 *
 * Runs in CDH's can_process_thread, so it must never block: queue full means drop and count.
 */
int __real_can_decode(const struct can_frame *f, can_packet_t *pkt);

int __wrap_can_decode(const struct can_frame *f, can_packet_t *pkt)
{
    struct can_cap c = {
        .src = (uint8_t)CAN_ID_SRC(f->id),
        .op = (uint16_t)CAN_ID_OP(f->id),
        .ts_ms = k_uptime_get_32(),
    };
    uint8_t n = can_dlc_to_bytes(f->dlc);

    c.len = (n > sizeof(c.data)) ? (uint8_t)sizeof(c.data) : n;
    memcpy(c.data, f->data, c.len);

    if (k_msgq_put(&can_cap_q, &c, K_NO_WAIT) == 0)
    {
        k_sem_give(&rx_sem); /* wake the link thread */
    }
    else
    {
        atomic_inc(&can_q_dropped);
    }

    return __real_can_decode(f, pkt);
}

/** Remember the newest frame for each (src, op). */
static void can_cache_store(const struct can_cap *c)
{
    for (uint8_t i = 0; i < can_cache_used; i++)
    {
        if (can_cache[i].src == c->src && can_cache[i].op == c->op)
        {
            can_cache[i] = *c;
            return;
        }
    }

    uint8_t slot = can_cache_used;

    if (can_cache_used < CAN_CACHE_SLOTS)
    {
        can_cache_used++;
    }
    else
    {
        slot = can_cache_next_evict;
        can_cache_next_evict = (uint8_t)((can_cache_next_evict + 1U) % CAN_CACHE_SLOTS);
    }
    can_cache[slot] = *c;
}

/* ------------------------------------------------------------------ */
/* UART RX interrupt                                                   */
/* ------------------------------------------------------------------ */

static void link_uart_isr(const struct device *dev, void *user_data)
{
    ARG_UNUSED(user_data);

    while (uart_irq_update(dev) && uart_irq_is_pending(dev))
    {
        if (!uart_irq_rx_ready(dev))
        {
            continue;
        }

        uint8_t buf[16];
        int n = uart_fifo_read(dev, buf, sizeof(buf));

        if (n <= 0)
        {
            continue;
        }

        uint32_t stored = ring_buf_put(&rx_rb, buf, (uint32_t)n);

        if (stored < (uint32_t)n)
        {
            atomic_add(&rx_dropped, (atomic_val_t)((uint32_t)n - stored));
        }
        k_sem_give(&rx_sem);
    }
}

/* ------------------------------------------------------------------ */
/* Transmit                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief Send one whole frame. The mutex keeps frames from interleaving if a second sender is
 *        ever added.
 * @return 0 on success, -EBUSY if the TX lock timed out, -EINVAL if the payload is too large.
 */
static int link_send_frame(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    static uint8_t tx_buf[PKT_MAX_FRAME];

    if (k_mutex_lock(&tx_mutex, K_MSEC(UART_LINK_TX_LOCK_MS)) != 0)
    {
        return -EBUSY;
    }

    size_t n = pkt_build(tx_buf, sizeof(tx_buf), type, seq, payload, len);

    if (n == 0)
    {
        k_mutex_unlock(&tx_mutex);
        return -EINVAL;
    }

    for (size_t i = 0; i < n; i++)
    {
        uart_poll_out(link_uart, tx_buf[i]);
    }
    k_mutex_unlock(&tx_mutex);

    return 0;
}

/** @brief Send a RESPONSE: payload is [cmd_id, status, data...], echoing the command's Seq. */
static void link_respond(uint8_t seq, uint8_t cmd_id, uint8_t status, const uint8_t *data,
                    uint8_t data_len)
{
    uint8_t payload[PKT_MAX_PAYLOAD];

    if ((size_t)data_len + 2U > sizeof(payload))
    {
        data_len = 0;
        status = PKT_STATUS_BAD_ARGS;
    }
    payload[0] = cmd_id;
    payload[1] = status;
    for (uint8_t i = 0; i < data_len; i++)
    {
        payload[2U + i] = data[i];
    }

    int err = link_send_frame(PKT_TYPE_RESPONSE, seq, payload, (uint8_t)(2U + data_len));

    if (err)
    {
        LOG_WRN("response to cmd 0x%02X failed: %d", cmd_id, err);
    }
}

/** @brief Fill @p out with the status block from current CDH state. */
static void link_status_block(uint8_t *out)
{
    (void)pkt_status_pack(out, (uint32_t)(k_uptime_get() / 1000), (uint8_t)current_mode,
                          (uint8_t)atomic_get(&pending_fault));
}

/* ------------------------------------------------------------------ */
/* CDH-local telemetry items                                           */
/* ------------------------------------------------------------------ */

/*
 * To add a new item streamed from CDH itself:
 *   1. add a PKT_TLM_* id in packet_link.h,
 *   2. write a fill function below (write the id byte first, return the total length),
 *   3. add one row to tlm_items[],
 *   4. add a decoder on the laptop (tools/arduino/telemetry.py).
 * Streaming (TLM_CTRL), one-shot reads (GET_TLM) and the shared timer are handled for you.
 */

struct tlm_item
{
    uint8_t id;
    size_t (*fill)(uint8_t *out); /**< writes id + data, returns bytes (<= PKT_MAX_PAYLOAD) */
    uint16_t period_ms;           /**< 0 = not streaming. Link thread only. */
    int64_t next_ms;
};

static size_t fill_status(uint8_t *out)
{
    out[0] = PKT_TLM_STATUS;
    link_status_block(&out[1]);

    return 1U + PKT_STATUS_BLOCK_LEN;
}

static size_t fill_settings(uint8_t *out)
{
    static const uint8_t ids[] = {CDH_SETTING_TEMP_SAFE_MIN_C, CDH_SETTING_TEMP_SAFE_MAX_C,
                                  CDH_SETTING_BATTERY_SAFE_PCT};

    out[0] = PKT_TLM_SETTINGS;
    for (size_t i = 0; i < sizeof(ids); i++)
    {
        pkt_put_u16(&out[1U + 2U * i], cdh_setting_get_wire(ids[i]));
    }

    return 1U + 2U * sizeof(ids);
}

/** Link health counters, all u32 since boot: can_forwarded, can_queue_dropped, uart_rx_dropped,
 *  frame_crc_errors. */
static size_t fill_link_stats(uint8_t *out)
{
    out[0] = PKT_TLM_LINK_STATS;
    pkt_put_u32(&out[1], can_fwd_count);
    pkt_put_u32(&out[5], (uint32_t)atomic_get(&can_q_dropped));
    pkt_put_u32(&out[9], (uint32_t)atomic_get(&rx_dropped_total));
    pkt_put_u32(&out[13], parser.crc_errors);

    return 17U;
}

static struct tlm_item tlm_items[] = {
    {.id = PKT_TLM_STATUS, .fill = fill_status},
    {.id = PKT_TLM_SETTINGS, .fill = fill_settings},
    {.id = PKT_TLM_LINK_STATS, .fill = fill_link_stats},
};

static struct tlm_item *tlm_find(uint8_t id)
{
    for (size_t i = 0; i < ARRAY_SIZE(tlm_items); i++)
    {
        if (tlm_items[i].id == id)
        {
            return &tlm_items[i];
        }
    }

    return NULL;
}

static void tlm_send_item(const struct tlm_item *it)
{
    uint8_t payload[PKT_MAX_PAYLOAD];
    size_t n = it->fill(payload);
    int err = link_send_frame(PKT_TYPE_TELEMETRY, tlm_seq++, payload, (uint8_t)n);

    if (err)
    {
        LOG_WRN("telemetry 0x%02X send failed: %d", it->id, err);
    }
}

/** @brief Stop every stream (items and CAN forwarding). */
static void stream_all_off(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(tlm_items); i++)
    {
        tlm_items[i].period_ms = 0;
    }
    can_fwd_on = false;
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */

static void link_cmd_set_setting(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    if (alen != 3U)
    {
        link_respond(seq, PKT_CMD_SET_SETTING, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint8_t id = args[0];
    int err = cdh_setting_set(id, pkt_get_u16(&args[1]));

    if (err)
    {
        LOG_WRN("setting %u rejected: %d", id, err);
        link_respond(seq, PKT_CMD_SET_SETTING, PKT_STATUS_BAD_SETTING, NULL, 0);
        return;
    }

    uint8_t data[2];

    pkt_put_u16(data, cdh_setting_get_wire(id));
    LOG_INF("setting %u = %d", id, (int)cdh_setting_get_int(id));
    link_respond(seq, PKT_CMD_SET_SETTING, PKT_STATUS_OK, data, sizeof(data));
}

/**
 * @brief SET_LED: drive led0..led2 on or off, using the same gpio_pin_set_dt() call as
 *        apps/tests/blinky. The pins are already configured as outputs by CDH's leds_init().
 *        Note led0 also pulses on every received CAN frame and led2 answers CAN OP_SET_LED, so
 *        either can be overwritten by CDH itself.
 */
static void link_cmd_set_led(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    const struct gpio_dt_spec *const leds[] = {&led0, &led1, &led2};

    if (alen != 2U || args[0] >= ARRAY_SIZE(leds) || args[1] > 1U)
    {
        link_respond(seq, PKT_CMD_SET_LED, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    int err = gpio_pin_set_dt(leds[args[0]], args[1]);

    if (err)
    {
        LOG_WRN("led%u set failed: %d", args[0], err);
        link_respond(seq, PKT_CMD_SET_LED, PKT_STATUS_BUSY, NULL, 0);
        return;
    }

    LOG_INF("led%u -> %u", args[0], args[1]);
    link_respond(seq, PKT_CMD_SET_LED, PKT_STATUS_OK, args, 2);
}

/**
 * @brief STREAM_CTRL: the master switch. enable=1 streams the STATUS item at period_ms (the
 *        original behavior). enable=0 stops EVERYTHING: all items and CAN forwarding. The bridge
 *        sketch sends STREAM_CTRL(off) when the laptop disconnects, so no stream can be left on.
 */
static void link_cmd_stream_ctrl(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    if (alen != 3U || args[0] > 1U)
    {
        link_respond(seq, PKT_CMD_STREAM_CTRL, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    if (args[0] == 1U)
    {
        uint16_t period = pkt_get_u16(&args[1]);

        if (period < PKT_MIN_STREAM_PERIOD_MS)
        {
            link_respond(seq, PKT_CMD_STREAM_CTRL, PKT_STATUS_BAD_ARGS, NULL, 0);
            return;
        }
        struct tlm_item *it = tlm_find(PKT_TLM_STATUS);

        it->period_ms = period;
        it->next_ms = k_uptime_get(); /* first frame right away */
        LOG_INF("status streaming on, %u ms", period);
    }
    else
    {
        stream_all_off();
        LOG_INF("all streaming off");
    }

    link_respond(seq, PKT_CMD_STREAM_CTRL, PKT_STATUS_OK, NULL, 0);
}

/** @brief TLM_CTRL: stream one CDH-local item every period_ms (0 = stop). */
static void link_cmd_tlm_ctrl(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    struct tlm_item *it = (alen == 3U) ? tlm_find(args[0]) : NULL;
    uint16_t period = (alen == 3U) ? pkt_get_u16(&args[1]) : 0;

    if (it == NULL || (period != 0U && period < PKT_MIN_TLM_PERIOD_MS))
    {
        link_respond(seq, PKT_CMD_TLM_CTRL, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    it->period_ms = period;
    it->next_ms = k_uptime_get();
    LOG_INF("tlm 0x%02X period %u ms", it->id, period);
    link_respond(seq, PKT_CMD_TLM_CTRL, PKT_STATUS_OK, NULL, 0);
}

/** @brief GET_TLM: one-shot read of a CDH-local item. Data is the item block without its id. */
static void link_cmd_get_tlm(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    struct tlm_item *it = (alen == 1U) ? tlm_find(args[0]) : NULL;

    if (it == NULL)
    {
        link_respond(seq, PKT_CMD_GET_TLM, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint8_t block[PKT_MAX_PAYLOAD];
    size_t n = it->fill(block);

    link_respond(seq, PKT_CMD_GET_TLM, PKT_STATUS_OK, &block[1], (uint8_t)(n - 1U));
}

/**
 * @brief CAN_FWD: forward received CAN frames whose opcode is in [op_min, op_max] as CAN_FRAME
 *        telemetry. Opcodes are 12 bits. enable=0 stops forwarding.
 */
static void link_cmd_can_fwd(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    if (alen != 5U || args[0] > 1U)
    {
        link_respond(seq, PKT_CMD_CAN_FWD, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint16_t lo = pkt_get_u16(&args[1]);
    uint16_t hi = pkt_get_u16(&args[3]);

    if (args[0] == 1U)
    {
        if (lo > hi || hi > OP_MAX)
        {
            link_respond(seq, PKT_CMD_CAN_FWD, PKT_STATUS_BAD_ARGS, NULL, 0);
            return;
        }
        can_fwd_min = lo;
        can_fwd_max = hi;
        can_fwd_on = true;
        LOG_INF("CAN forwarding on, ops 0x%03X..0x%03X", lo, hi);
    }
    else
    {
        can_fwd_on = false;
        LOG_INF("CAN forwarding off");
    }

    link_respond(seq, PKT_CMD_CAN_FWD, PKT_STATUS_OK, NULL, 0);
}

/**
 * @brief GET_CAN: latest cached frame for (src, op). src 0xFF matches any source. Data is the
 *        CAN_FRAME block without its tlm_id: [src, op (u16), ts_ms (u32), data...].
 */
static void link_cmd_get_can(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    if (alen != 3U)
    {
        link_respond(seq, PKT_CMD_GET_CAN, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint16_t op = pkt_get_u16(&args[1]);

    for (uint8_t i = 0; i < can_cache_used; i++)
    {
        const struct can_cap *c = &can_cache[i];

        if (c->op == op && (args[0] == 0xFFU || args[0] == c->src))
        {
            uint8_t block[PKT_MAX_PAYLOAD];
            /* A response carries two header bytes of its own, so allow one less data byte. */
            size_t len = (c->len > PKT_CAN_TLM_MAX_DATA - 1U) ? PKT_CAN_TLM_MAX_DATA - 1U : c->len;
            size_t n = pkt_can_tlm_pack(block, sizeof(block), c->src, c->op, c->ts_ms, c->data, len);

            link_respond(seq, PKT_CMD_GET_CAN, PKT_STATUS_OK, &block[1], (uint8_t)(n - 1U));
            return;
        }
    }

    link_respond(seq, PKT_CMD_GET_CAN, PKT_STATUS_NOT_FOUND, NULL, 0);
}

static void link_handle_command(const pkt_frame_t *f)
{
    if (f->len < 1U)
    {
        link_respond(f->seq, 0, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint8_t cmd = f->payload[0];
    const uint8_t *args = &f->payload[1];
    uint8_t alen = (uint8_t)(f->len - 1U);

    switch (cmd)
    {
    case PKT_CMD_PING:
        link_respond(f->seq, cmd, (alen == 0U) ? PKT_STATUS_OK : PKT_STATUS_BAD_ARGS, NULL, 0);
        break;

    case PKT_CMD_STATUS_REQ:
        if (alen != 0U)
        {
            link_respond(f->seq, cmd, PKT_STATUS_BAD_ARGS, NULL, 0);
        }
        else
        {
            uint8_t block[PKT_STATUS_BLOCK_LEN];

            link_status_block(block);
            link_respond(f->seq, cmd, PKT_STATUS_OK, block, sizeof(block));
        }
        break;

    case PKT_CMD_SET_SETTING:
        link_cmd_set_setting(f->seq, args, alen);
        break;

    case PKT_CMD_STREAM_CTRL:
        link_cmd_stream_ctrl(f->seq, args, alen);
        break;

    case PKT_CMD_SET_LED:
        link_cmd_set_led(f->seq, args, alen);
        break;

    case PKT_CMD_CAN_FWD:
        link_cmd_can_fwd(f->seq, args, alen);
        break;

    case PKT_CMD_TLM_CTRL:
        link_cmd_tlm_ctrl(f->seq, args, alen);
        break;

    case PKT_CMD_GET_TLM:
        link_cmd_get_tlm(f->seq, args, alen);
        break;

    case PKT_CMD_GET_CAN:
        link_cmd_get_can(f->seq, args, alen);
        break;

    default:
        LOG_WRN("unknown command 0x%02X", cmd);
        link_respond(f->seq, cmd, PKT_STATUS_UNKNOWN_CMD, NULL, 0);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Link thread                                                         */
/* ------------------------------------------------------------------ */

/** @brief Move received bytes through the parser and handle every complete frame. */
static void link_drain_rx(void)
{
    uint8_t byte;
    pkt_frame_t frame;

    while (ring_buf_get(&rx_rb, &byte, 1) == 1U)
    {
        if (!pkt_parser_push(&parser, byte))
        {
            /* Cannot happen while next() is drained after every push; recover anyway. */
            LOG_ERR("parser buffer overflow, resetting");
            pkt_parser_init(&parser);
            continue;
        }

        while (pkt_parser_next(&parser, &frame))
        {
            if (frame.type == PKT_TYPE_COMMAND)
            {
                link_handle_command(&frame);
            }
            /* Other frame types are not meant for CDH and are ignored. */
        }
    }

    atomic_val_t dropped = atomic_set(&rx_dropped, 0);

    if (dropped != 0)
    {
        atomic_add(&rx_dropped_total, dropped);
        LOG_WRN("UART RX overrun: %d byte(s) dropped", (int)dropped);
    }
}

/** @brief Cache every captured CAN frame and forward those inside the opcode filter. */
static void link_drain_can(void)
{
    struct can_cap c;
    uint8_t payload[PKT_MAX_PAYLOAD];

    while (k_msgq_get(&can_cap_q, &c, K_NO_WAIT) == 0)
    {
        can_cache_store(&c);

        if (can_fwd_on && c.op >= can_fwd_min && c.op <= can_fwd_max)
        {
            size_t n = pkt_can_tlm_pack(payload, sizeof(payload), c.src, c.op, c.ts_ms, c.data,
                                        c.len);

            if (link_send_frame(PKT_TYPE_TELEMETRY, tlm_seq++, payload, (uint8_t)n) == 0)
            {
                can_fwd_count++;
            }
        }
    }
}

/**
 * @brief Link thread: wake on received bytes or when the next telemetry frame is due.
 *
 * Deliberately NOT registered in common/health.h. A bench-only thread must not be able to raise
 * FAULT_THREAD_HUNG in CDH, and it must not use up a health slot, so CDH's supervision stays
 * identical to the flight build.
 */
static void link_thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a);
    ARG_UNUSED(b);
    ARG_UNUSED(c);

    LOG_INF("uart_link_thread started");

    while (1)
    {
        /* Sleep until a byte or CAN frame arrives, or until the soonest stream is due. */
        k_timeout_t wait = K_FOREVER;
        int64_t soonest = INT64_MAX;

        for (size_t i = 0; i < ARRAY_SIZE(tlm_items); i++)
        {
            if (tlm_items[i].period_ms != 0U && tlm_items[i].next_ms < soonest)
            {
                soonest = tlm_items[i].next_ms;
            }
        }
        if (soonest != INT64_MAX)
        {
            int64_t left = soonest - k_uptime_get();

            wait = (left > 0) ? K_MSEC(left) : K_NO_WAIT;
        }

        (void)k_sem_take(&rx_sem, wait);
        link_drain_rx();
        link_drain_can();

        int64_t now = k_uptime_get();

        for (size_t i = 0; i < ARRAY_SIZE(tlm_items); i++)
        {
            struct tlm_item *it = &tlm_items[i];

            if (it->period_ms != 0U && now >= it->next_ms)
            {
                tlm_send_item(it);
                it->next_ms += it->period_ms;
                if (it->next_ms <= now)
                {
                    it->next_ms = now + it->period_ms; /* fell behind: do not burst */
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */

static int uart_link_init(const struct device *uart)
{
    if (uart == NULL)
    {
        return -EINVAL;
    }
    if (!device_is_ready(uart))
    {
        LOG_ERR("link UART not ready");
        return -ENODEV;
    }

    link_uart = uart;
    pkt_parser_init(&parser);
    stream_all_off(); /* streaming is always off after a boot */

    int err = uart_irq_callback_user_data_set(uart, link_uart_isr, NULL);

    if (err < 0)
    {
        LOG_ERR("uart_irq_callback_user_data_set failed: %d", err);
        return err;
    }
    uart_irq_rx_enable(uart);

    k_tid_t tid = k_thread_create(&link_thread_data, link_stack, K_THREAD_STACK_SIZEOF(link_stack),
                                  link_thread, NULL, NULL, NULL, PRIO_UART_LINK, 0, K_NO_WAIT);

    k_thread_name_set(tid, "uart_link");
    LOG_INF("UART link up");

    return 0;
}

/**
 * @brief Start the link before main() runs.
 *
 * A failure is logged but never fails boot: this link is a test aid and must not stop CDH from
 * starting.
 */
static int cdh_uart_start(void)
{
    int err = uart_link_init(DEVICE_DT_GET(LINK_UART_NODE));

    if (err)
    {
        LOG_ERR("UART link failed to start: %d", err);
    }

    return 0;
}

SYS_INIT(cdh_uart_start, APPLICATION, 90);

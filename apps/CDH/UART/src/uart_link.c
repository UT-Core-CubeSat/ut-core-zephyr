/**
 * @file uart_link.c
 * @brief UART link implementation. See uart_link.h.
 *
 * Data path: UART RX interrupt -> ring buffer -> link thread -> parser -> command handler ->
 * response frame out via uart_poll_out. Only the link thread touches the parser and the
 * streaming state, so those need no locking.
 */

#include "uart_link.h"

#include <errno.h>

#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

#include "cdh_settings.h"
#include "packet_link.h"
#include "uart_cfg.h"

/** @cond */ /* Hidden from Doxygen, or it will mistake these macro-defined objects as functions */
LOG_MODULE_REGISTER(uart_link, LOG_LEVEL_INF);

RING_BUF_DECLARE(rx_rb, UART_LINK_RX_BUF_SIZE);
static K_SEM_DEFINE(rx_sem, 0, 1);
static K_MUTEX_DEFINE(tx_mutex);
K_THREAD_STACK_DEFINE(link_stack, UART_LINK_STACK_SIZE);
/** @endcond */

static struct k_thread link_thread_data;

static const struct device *link_uart;
static const struct uart_link_ops *link_ops;

static pkt_parser_t parser;

/** Bytes the ISR could not store because the ring buffer was full. */
static atomic_t rx_dropped;

/* Telemetry streaming state. Link thread only. */
static bool stream_on;
static uint32_t stream_period_ms;
static int64_t stream_next_ms;
static uint8_t tlm_seq;

/* ------------------------------------------------------------------ */
/* UART RX interrupt                                                   */
/* ------------------------------------------------------------------ */

static void uart_isr(const struct device *dev, void *user_data)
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
static int send_frame(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len)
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
static void respond(uint8_t seq, uint8_t cmd_id, uint8_t status, const uint8_t *data,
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

    int err = send_frame(PKT_TYPE_RESPONSE, seq, payload, (uint8_t)(2U + data_len));

    if (err)
    {
        LOG_WRN("response to cmd 0x%02X failed: %d", cmd_id, err);
    }
}

/** @brief Fill @p out with the status block from current CDH state. */
static void status_block(uint8_t *out)
{
    (void)pkt_status_pack(out, (uint32_t)(k_uptime_get() / 1000), link_ops->get_mode(),
                          link_ops->get_fault());
}

static void send_telemetry(void)
{
    uint8_t payload[1U + PKT_STATUS_BLOCK_LEN];

    payload[0] = PKT_TLM_STATUS;
    status_block(&payload[1]);

    int err = send_frame(PKT_TYPE_TELEMETRY, tlm_seq++, payload, sizeof(payload));

    if (err)
    {
        LOG_WRN("telemetry send failed: %d", err);
    }
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */

static void cmd_set_setting(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    if (alen != 3U)
    {
        respond(seq, PKT_CMD_SET_SETTING, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint8_t id = args[0];
    int err = cdh_setting_set(id, pkt_get_u16(&args[1]));

    if (err)
    {
        LOG_WRN("setting %u rejected: %d", id, err);
        respond(seq, PKT_CMD_SET_SETTING, PKT_STATUS_BAD_SETTING, NULL, 0);
        return;
    }

    uint8_t data[2];

    pkt_put_u16(data, cdh_setting_get_wire(id));
    LOG_INF("setting %u = %d", id, (int)cdh_setting_get_int(id));
    respond(seq, PKT_CMD_SET_SETTING, PKT_STATUS_OK, data, sizeof(data));
}

static void cmd_stream_ctrl(uint8_t seq, const uint8_t *args, uint8_t alen)
{
    if (alen != 3U || args[0] > 1U)
    {
        respond(seq, PKT_CMD_STREAM_CTRL, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    if (args[0] == 1U)
    {
        uint16_t period = pkt_get_u16(&args[1]);

        if (period < PKT_MIN_STREAM_PERIOD_MS)
        {
            respond(seq, PKT_CMD_STREAM_CTRL, PKT_STATUS_BAD_ARGS, NULL, 0);
            return;
        }
        stream_period_ms = period;
        stream_next_ms = k_uptime_get(); /* first frame right away */
        stream_on = true;
        LOG_INF("telemetry streaming on, %u ms", period);
    }
    else
    {
        stream_on = false;
        LOG_INF("telemetry streaming off");
    }

    respond(seq, PKT_CMD_STREAM_CTRL, PKT_STATUS_OK, NULL, 0);
}

static void handle_command(const pkt_frame_t *f)
{
    if (f->len < 1U)
    {
        respond(f->seq, 0, PKT_STATUS_BAD_ARGS, NULL, 0);
        return;
    }

    uint8_t cmd = f->payload[0];
    const uint8_t *args = &f->payload[1];
    uint8_t alen = (uint8_t)(f->len - 1U);

    switch (cmd)
    {
    case PKT_CMD_PING:
        respond(f->seq, cmd, (alen == 0U) ? PKT_STATUS_OK : PKT_STATUS_BAD_ARGS, NULL, 0);
        break;

    case PKT_CMD_STATUS_REQ:
        if (alen != 0U)
        {
            respond(f->seq, cmd, PKT_STATUS_BAD_ARGS, NULL, 0);
        }
        else
        {
            uint8_t block[PKT_STATUS_BLOCK_LEN];

            status_block(block);
            respond(f->seq, cmd, PKT_STATUS_OK, block, sizeof(block));
        }
        break;

    case PKT_CMD_SET_SETTING:
        cmd_set_setting(f->seq, args, alen);
        break;

    case PKT_CMD_STREAM_CTRL:
        cmd_stream_ctrl(f->seq, args, alen);
        break;

    default:
        LOG_WRN("unknown command 0x%02X", cmd);
        respond(f->seq, cmd, PKT_STATUS_UNKNOWN_CMD, NULL, 0);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Link thread                                                         */
/* ------------------------------------------------------------------ */

/** @brief Move received bytes through the parser and handle every complete frame. */
static void drain_rx(void)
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
                handle_command(&frame);
            }
            /* Other frame types are not meant for CDH and are ignored. */
        }
    }

    atomic_val_t dropped = atomic_set(&rx_dropped, 0);

    if (dropped != 0)
    {
        LOG_WRN("UART RX overrun: %d byte(s) dropped", (int)dropped);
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
        k_timeout_t wait = K_FOREVER;

        if (stream_on)
        {
            int64_t left = stream_next_ms - k_uptime_get();

            wait = (left > 0) ? K_MSEC(left) : K_NO_WAIT;
        }

        (void)k_sem_take(&rx_sem, wait);
        drain_rx();

        if (stream_on)
        {
            int64_t now = k_uptime_get();

            if (now >= stream_next_ms)
            {
                send_telemetry();
                stream_next_ms += stream_period_ms;
                if (stream_next_ms <= now)
                {
                    stream_next_ms = now + stream_period_ms; /* fell behind: do not burst */
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */

int uart_link_init(const struct device *uart, const struct uart_link_ops *ops)
{
    if (uart == NULL || ops == NULL || ops->get_mode == NULL || ops->get_fault == NULL)
    {
        return -EINVAL;
    }
    if (!device_is_ready(uart))
    {
        LOG_ERR("link UART not ready");
        return -ENODEV;
    }

    link_uart = uart;
    link_ops = ops;
    pkt_parser_init(&parser);
    stream_on = false; /* streaming is always off after a boot */

    int err = uart_irq_callback_user_data_set(uart, uart_isr, NULL);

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

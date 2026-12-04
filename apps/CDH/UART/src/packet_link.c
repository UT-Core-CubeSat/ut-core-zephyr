/**
 * @file packet_link.c
 * @brief Frame builder, CRC and streaming parser. See packet_link.h.
 *
 * The parser deliberately mirrors tools/arduino/packet_proto.py (FrameParser) so both ends
 * accept and reject exactly the same byte streams.
 */

#include "packet_link.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* CRC                                                                 */
/* ------------------------------------------------------------------ */

uint16_t pkt_crc16(const uint8_t *data, size_t len, uint16_t crc)
{
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int bit = 0; bit < 8; bit++)
        {
            if (crc & 0x8000U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/* ------------------------------------------------------------------ */
/* Builder                                                             */
/* ------------------------------------------------------------------ */

size_t pkt_build(uint8_t *out, size_t cap, uint8_t type, uint8_t seq,
                 const uint8_t *payload, uint8_t len)
{
    if (len > PKT_MAX_PAYLOAD)
    {
        return 0;
    }

    size_t total = PKT_HEADER_LEN + len + PKT_CRC_LEN;

    if (cap < total)
    {
        return 0;
    }

    out[0] = PKT_SYNC0;
    out[1] = PKT_SYNC1;
    out[2] = 0; /* flags */
    out[3] = len;
    out[4] = type;
    out[5] = seq;
    if (len > 0)
    {
        memcpy(&out[PKT_HEADER_LEN], payload, len);
    }

    uint16_t crc = pkt_crc16(&out[2], (size_t)(PKT_HEADER_LEN - 2U) + len, 0xFFFFU);

    pkt_put_u16(&out[PKT_HEADER_LEN + len], crc);

    return total;
}

/* ------------------------------------------------------------------ */
/* Parser                                                              */
/* ------------------------------------------------------------------ */

/** Remove the first n bytes of the buffer. */
static void drop(pkt_parser_t *p, size_t n)
{
    if (n >= p->len)
    {
        p->len = 0;
        return;
    }
    memmove(p->buf, &p->buf[n], p->len - n);
    p->len -= n;
}

/** Index of the first sync marker in the buffer, or -1. */
static int find_sync(const pkt_parser_t *p)
{
    for (size_t i = 0; i + 1U < p->len; i++)
    {
        if (p->buf[i] == PKT_SYNC0 && p->buf[i + 1U] == PKT_SYNC1)
        {
            return (int)i;
        }
    }

    return -1;
}

void pkt_parser_init(pkt_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

bool pkt_parser_push(pkt_parser_t *p, uint8_t byte)
{
    if (p->len >= sizeof(p->buf))
    {
        return false;
    }
    p->buf[p->len++] = byte;

    return true;
}

bool pkt_parser_next(pkt_parser_t *p, pkt_frame_t *out)
{
    while (1)
    {
        int idx = find_sync(p);

        if (idx < 0)
        {
            /* Keep a trailing byte that could be the first half of a sync marker. */
            size_t keep = (p->len > 0 && p->buf[p->len - 1U] == PKT_SYNC0) ? 1U : 0U;

            p->resyncs += (uint32_t)(p->len - keep);
            drop(p, p->len - keep);
            return false;
        }
        if (idx > 0)
        {
            p->resyncs += (uint32_t)idx;
            drop(p, (size_t)idx);
        }

        if (p->len < PKT_HEADER_LEN)
        {
            return false; /* need more bytes for the header */
        }

        uint8_t length = p->buf[3];

        if (length > PKT_MAX_PAYLOAD)
        {
            p->length_errors++;
            drop(p, 1U); /* false sync; move past it */
            continue;
        }

        size_t total = PKT_HEADER_LEN + length + PKT_CRC_LEN;

        if (p->len < total)
        {
            return false; /* need more bytes for the rest of the frame */
        }

        uint16_t calc = pkt_crc16(&p->buf[2], (size_t)(PKT_HEADER_LEN - 2U) + length, 0xFFFFU);
        uint16_t rx = pkt_get_u16(&p->buf[PKT_HEADER_LEN + length]);

        if (calc != rx)
        {
            p->crc_errors++;
            drop(p, 1U);
            continue;
        }

        out->flags = p->buf[2];
        out->len = length;
        out->type = p->buf[4];
        out->seq = p->buf[5];
        if (length > 0)
        {
            memcpy(out->payload, &p->buf[PKT_HEADER_LEN], length);
        }
        drop(p, total);

        return true;
    }
}

/* ------------------------------------------------------------------ */
/* Status block                                                        */
/* ------------------------------------------------------------------ */

size_t pkt_status_pack(uint8_t *out, uint32_t uptime_s, uint8_t state, uint8_t error_flags)
{
    pkt_put_u32(out, uptime_s);
    out[4] = state;
    out[5] = error_flags;

    return PKT_STATUS_BLOCK_LEN;
}

size_t pkt_can_tlm_pack(uint8_t *out, size_t cap, uint8_t src, uint16_t op, uint32_t ts_ms,
                        const uint8_t *data, size_t len)
{
    if (len > PKT_CAN_TLM_MAX_DATA)
    {
        len = PKT_CAN_TLM_MAX_DATA;
    }
    if (cap < PKT_CAN_TLM_HDR_LEN + len)
    {
        return 0;
    }

    out[0] = PKT_TLM_CAN_FRAME;
    out[1] = src;
    pkt_put_u16(&out[2], op);
    pkt_put_u32(&out[4], ts_ms);
    for (size_t i = 0; i < len; i++)
    {
        out[PKT_CAN_TLM_HDR_LEN + i] = data[i];
    }

    return PKT_CAN_TLM_HDR_LEN + len;
}

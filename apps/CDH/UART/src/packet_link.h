#pragma once

/**
 * @file packet_link.h
 * @brief Framed packet protocol for the laptop <-> ESP32 <-> CDH UART link.
 *
 * BENCH/TEST ONLY: this file belongs to apps/CDH/UART and must never be built into the flight
 * CDH app. Must not depend on Zephyr, so it can be unit tested on the host.
 *
 * Wire format (all multi-byte fields big-endian):
 *
 *   Sync(2)=A5 5A | Flags(1) | Length(1) | Type(1) | Seq(1) | Payload(0..64) | CRC16(2)
 *
 * CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout) over Flags
 * through the last payload byte, sent big-endian. The reference implementation and the
 * specification are tools/arduino/packet_proto.py and tools/arduino/README.md.
 *
 * Receiving:
 * @code{.c}
 * pkt_parser_t parser;
 * pkt_frame_t frame;
 *
 * pkt_parser_init(&parser);
 * // for each received byte b:
 * pkt_parser_push(&parser, b);
 * while (pkt_parser_next(&parser, &frame)) {
 *     // handle frame
 * }
 * @endcode
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Frame constants                                                     */
/* ------------------------------------------------------------------ */

#define PKT_SYNC0 0xA5U
#define PKT_SYNC1 0x5AU

/** Largest payload a frame may carry. */
#define PKT_MAX_PAYLOAD 64U

/** Sync(2) + flags + length + type + seq. */
#define PKT_HEADER_LEN 6U
#define PKT_CRC_LEN 2U

/** Largest complete frame on the wire. */
#define PKT_MAX_FRAME (PKT_HEADER_LEN + PKT_MAX_PAYLOAD + PKT_CRC_LEN)

/** Shortest telemetry period CDH accepts. */
#define PKT_MIN_STREAM_PERIOD_MS 100U

/* ------------------------------------------------------------------ */
/* Message IDs                                                         */
/* ------------------------------------------------------------------ */

/** Frame types. */
#define PKT_TYPE_COMMAND 0x01U   /**< laptop -> CDH                                   */
#define PKT_TYPE_RESPONSE 0x02U  /**< CDH -> laptop, echoes the command's Seq         */
#define PKT_TYPE_TELEMETRY 0x03U /**< CDH -> laptop, unsolicited, own Seq counter     */

/** Command IDs (payload byte 0 of a COMMAND frame). */
#define PKT_CMD_PING 0x01U        /**< no args                                        */
#define PKT_CMD_STATUS_REQ 0x02U  /**< no args                                        */
#define PKT_CMD_SET_SETTING 0x03U /**< setting_id (u8), value (u16)                   */
#define PKT_CMD_STREAM_CTRL 0x04U /**< enable (u8), period_ms (u16)                   */
#define PKT_CMD_SET_LED 0x05U     /**< led (u8, 0..2), state (u8, 0 off / 1 on)       */
#define PKT_CMD_CAN_FWD 0x06U     /**< enable (u8), op_min (u16), op_max (u16)        */
#define PKT_CMD_TLM_CTRL 0x07U    /**< tlm_id (u8), period_ms (u16), 0 = off          */
#define PKT_CMD_GET_TLM 0x08U     /**< tlm_id (u8); response data = that item's block */
#define PKT_CMD_GET_CAN 0x09U     /**< src (u8, 0xFF = any), op (u16); latest frame   */

/** Response status codes (payload byte 1 of a RESPONSE frame). */
#define PKT_STATUS_OK 0x00U
#define PKT_STATUS_UNKNOWN_CMD 0x01U
#define PKT_STATUS_BAD_ARGS 0x02U
#define PKT_STATUS_BUSY 0x03U
#define PKT_STATUS_BAD_SETTING 0x04U
#define PKT_STATUS_NOT_FOUND 0x05U /**< nothing cached or matching the request */

/** Telemetry IDs (payload byte 0 of a TELEMETRY frame). */
#define PKT_TLM_STATUS 0x01U
#define PKT_TLM_CAN_FRAME 0x10U   /**< a CAN frame CDH received, forwarded as-is        */
#define PKT_TLM_SETTINGS 0x20U    /**< runtime settings: 3 x u16                         */
#define PKT_TLM_LINK_STATS 0x21U  /**< UART link counters, see main.c                    */

/** Shortest period a telemetry item may be streamed at. */
#define PKT_MIN_TLM_PERIOD_MS 100U

/**
 * CAN_FRAME telemetry payload: [tlm_id, src, op (u16), cdh_uptime_ms (u32), data...].
 * The data length is whatever remains of the frame. Data beyond the maximum is cut off.
 */
#define PKT_CAN_TLM_HDR_LEN 8U
#define PKT_CAN_TLM_MAX_DATA (PKT_MAX_PAYLOAD - PKT_CAN_TLM_HDR_LEN)

/** Status block: uptime_s (u32), state (u8), error_flags (u8). */
#define PKT_STATUS_BLOCK_LEN 6U

/* ------------------------------------------------------------------ */
/* Types                                                               */
/* ------------------------------------------------------------------ */

/** A decoded, CRC-valid frame. */
typedef struct
{
    uint8_t flags;
    uint8_t type;
    uint8_t seq;
    uint8_t len; /**< valid bytes in payload, 0..PKT_MAX_PAYLOAD */
    uint8_t payload[PKT_MAX_PAYLOAD];
} pkt_frame_t;

/** Streaming parser state. Treat as opaque except for the counters. */
typedef struct
{
    uint8_t buf[PKT_MAX_FRAME];
    size_t len;
    uint32_t crc_errors;    /**< frames dropped for a bad CRC                       */
    uint32_t length_errors; /**< false syncs rejected for a length above the cap    */
    uint32_t resyncs;       /**< bytes discarded while hunting for a sync marker    */
} pkt_parser_t;

/* ------------------------------------------------------------------ */
/* Byte-order helpers (big-endian)                                     */
/* ------------------------------------------------------------------ */

/** Write a 16-bit value into p[0..1], most significant byte first. */
static inline void pkt_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v);
}

/** Write a 32-bit value into p[0..3], most significant byte first. */
static inline void pkt_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v);
}

/** Read a 16-bit value from p[0..1], most significant byte first. */
static inline uint16_t pkt_get_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */

/**
 * @brief CRC-16/CCITT-FALSE.
 * @param data Bytes to checksum. Must not be NULL unless len is 0.
 * @param len  Number of bytes.
 * @param crc  Running value; pass 0xFFFF to start a new checksum.
 */
uint16_t pkt_crc16(const uint8_t *data, size_t len, uint16_t crc);

/**
 * @brief Build a complete frame (flags = 0).
 * @param out     Destination buffer. Must not be NULL.
 * @param cap     Size of @p out in bytes.
 * @param type    PKT_TYPE_*.
 * @param seq     Sequence number.
 * @param payload Payload bytes, or NULL when len is 0.
 * @param len     Payload length, at most PKT_MAX_PAYLOAD.
 * @return Frame length in bytes, or 0 if len is too large or cap is too small.
 */
size_t pkt_build(uint8_t *out, size_t cap, uint8_t type, uint8_t seq,
                 const uint8_t *payload, uint8_t len);

/** @brief Reset a parser and its counters. @p p must not be NULL. */
void pkt_parser_init(pkt_parser_t *p);

/**
 * @brief Add one received byte to the parser.
 * @return false if the internal buffer is full (the byte was dropped). This cannot happen when
 *         pkt_parser_next() is called until it returns false after every push.
 */
bool pkt_parser_push(pkt_parser_t *p, uint8_t byte);

/**
 * @brief Extract the next complete, CRC-valid frame from the buffered bytes.
 *
 * Discards garbage before a sync marker, rejects lengths above PKT_MAX_PAYLOAD and frames with a
 * bad CRC, and resynchronizes by moving one byte past a false sync. Call repeatedly after a push
 * until it returns false, because one push can complete more than one frame.
 *
 * @param p   Parser. Must not be NULL.
 * @param out Receives the frame when true is returned. Must not be NULL.
 * @return true if a frame was written to @p out.
 */
bool pkt_parser_next(pkt_parser_t *p, pkt_frame_t *out);

/**
 * @brief Pack the status block (uptime_s u32, state u8, error_flags u8), big-endian.
 * @param out Destination, at least PKT_STATUS_BLOCK_LEN bytes. Must not be NULL.
 * @return PKT_STATUS_BLOCK_LEN.
 */
size_t pkt_status_pack(uint8_t *out, uint32_t uptime_s, uint8_t state, uint8_t error_flags);

/**
 * @brief Pack a CAN_FRAME telemetry payload (including the tlm_id byte), big-endian.
 * @param out   Destination. Must not be NULL.
 * @param cap   Size of @p out.
 * @param src   CAN source node.
 * @param op    CAN opcode (12 bits).
 * @param ts_ms CDH uptime when the frame was received.
 * @param data  CAN payload (may be NULL if @p len is 0).
 * @param len   CAN payload length. Anything above PKT_CAN_TLM_MAX_DATA is truncated.
 * @return Bytes written, or 0 if @p cap is too small.
 */
size_t pkt_can_tlm_pack(uint8_t *out, size_t cap, uint8_t src, uint16_t op, uint32_t ts_ms,
                        const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

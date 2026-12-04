/**
 * @file test_packet_link.c
 * @brief Host-side unit tests for src/packet_link.c.
 *
 * Mirrors tools/arduino/test_packet_proto.py: the golden vectors below must stay identical to
 * the ones in tools/arduino/README.md, and the parser cases are the same cases the Python
 * reference is tested with.
 *
 * Built and run on a development machine, not on target hardware (from the repo root):
 *   cmake -S apps/CDH/UART/tests -B build/uart-host-tests
 *   cmake --build build/uart-host-tests
 *   ctest --test-dir build/uart-host-tests --output-on-failure
 */

/* Keep assert() active even in Release builds. Must come before <assert.h>. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "packet_link.h"

/* ------------------------------------------------------------------ */
/* Golden vectors (same bytes as tools/arduino/README.md)              */
/* ------------------------------------------------------------------ */

static const uint8_t VEC_PING[] = {0xA5, 0x5A, 0x00, 0x01, 0x01, 0x01, 0x01, 0x73, 0x98};
static const uint8_t VEC_STATUS_REQ[] = {0xA5, 0x5A, 0x00, 0x01, 0x01, 0x02, 0x02, 0x16, 0xA8};
static const uint8_t VEC_SET_SETTING[] = {0xA5, 0x5A, 0x00, 0x04, 0x01, 0x03,
                                          0x03, 0x03, 0x01, 0xF4, 0x05, 0xAC};
static const uint8_t VEC_PING_RESP[] = {0xA5, 0x5A, 0x00, 0x02, 0x02, 0x01,
                                        0x01, 0x00, 0xA3, 0xFA};
/* STREAM_CTRL(off, 100 ms), seq 0: the frame hardcoded in tools/arduino/cdh_bridge. */
static const uint8_t VEC_STREAM_OFF[] = {0xA5, 0x5A, 0x00, 0x04, 0x01, 0x00,
                                         0x04, 0x00, 0x00, 0x64, 0x53, 0x8B};

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

/** Push every byte, draining frames after each one, as the real RX path does. */
static size_t feed(pkt_parser_t *p, const uint8_t *data, size_t len, pkt_frame_t *frames,
                   size_t max_frames)
{
    size_t count = 0;
    pkt_frame_t f;

    for (size_t i = 0; i < len; i++)
    {
        assert(pkt_parser_push(p, data[i]));
        while (pkt_parser_next(p, &f))
        {
            assert(count < max_frames);
            frames[count++] = f;
        }
    }

    return count;
}

static void check_build(const uint8_t *vec, size_t vec_len, uint8_t type, uint8_t seq,
                        const uint8_t *payload, uint8_t len)
{
    uint8_t out[PKT_MAX_FRAME];
    size_t n = pkt_build(out, sizeof(out), type, seq, payload, len);

    assert(n == vec_len);
    assert(memcmp(out, vec, vec_len) == 0);
}

/* ------------------------------------------------------------------ */
/* CRC and builder                                                     */
/* ------------------------------------------------------------------ */

static void test_crc(void)
{
    assert(pkt_crc16((const uint8_t *)"123456789", 9, 0xFFFF) == 0x29B1);
    assert(pkt_crc16(NULL, 0, 0xFFFF) == 0xFFFF);
    /* Running value: checksumming in two pieces equals one piece. */
    uint16_t part = pkt_crc16((const uint8_t *)"12345", 5, 0xFFFF);

    assert(pkt_crc16((const uint8_t *)"6789", 4, part) == 0x29B1);
}

static void test_build_golden(void)
{
    const uint8_t ping[] = {PKT_CMD_PING};
    const uint8_t status_req[] = {PKT_CMD_STATUS_REQ};
    const uint8_t set_setting[] = {PKT_CMD_SET_SETTING, 0x03, 0x01, 0xF4}; /* id 3 = 500 */
    const uint8_t ping_resp[] = {PKT_CMD_PING, PKT_STATUS_OK};
    const uint8_t stream_off[] = {PKT_CMD_STREAM_CTRL, 0x00, 0x00, 0x64};

    check_build(VEC_PING, sizeof(VEC_PING), PKT_TYPE_COMMAND, 1, ping, 1);
    check_build(VEC_STATUS_REQ, sizeof(VEC_STATUS_REQ), PKT_TYPE_COMMAND, 2, status_req, 1);
    check_build(VEC_SET_SETTING, sizeof(VEC_SET_SETTING), PKT_TYPE_COMMAND, 3, set_setting, 4);
    check_build(VEC_PING_RESP, sizeof(VEC_PING_RESP), PKT_TYPE_RESPONSE, 1, ping_resp, 2);
    check_build(VEC_STREAM_OFF, sizeof(VEC_STREAM_OFF), PKT_TYPE_COMMAND, 0, stream_off, 4);
}

static void test_build_limits(void)
{
    uint8_t payload[PKT_MAX_PAYLOAD + 1] = {0};
    uint8_t out[PKT_MAX_FRAME];

    assert(pkt_build(out, sizeof(out), PKT_TYPE_COMMAND, 0, payload, PKT_MAX_PAYLOAD) ==
           PKT_MAX_FRAME);
    assert(pkt_build(out, sizeof(out), PKT_TYPE_COMMAND, 0, payload, PKT_MAX_PAYLOAD + 1) == 0);
    /* Destination too small by one byte. */
    assert(pkt_build(out, sizeof(VEC_PING) - 1, PKT_TYPE_COMMAND, 1, payload, 1) == 0);
    /* Empty payload is legal and needs no payload pointer. */
    assert(pkt_build(out, sizeof(out), PKT_TYPE_COMMAND, 0, NULL, 0) ==
           PKT_HEADER_LEN + PKT_CRC_LEN);
}

static void test_status_pack(void)
{
    uint8_t out[PKT_STATUS_BLOCK_LEN];
    const uint8_t expect[] = {0x00, 0x00, 0x01, 0x00, 0x02, 0x80};

    assert(pkt_status_pack(out, 256, 2, 0x80) == PKT_STATUS_BLOCK_LEN);
    assert(memcmp(out, expect, sizeof(expect)) == 0);
}

/* ------------------------------------------------------------------ */
/* Parser                                                              */
/* ------------------------------------------------------------------ */

static void test_parse_single(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];

    pkt_parser_init(&p);
    assert(feed(&p, VEC_PING, sizeof(VEC_PING), fr, 4) == 1);
    assert(fr[0].type == PKT_TYPE_COMMAND && fr[0].seq == 1 && fr[0].len == 1);
    assert(fr[0].payload[0] == PKT_CMD_PING && fr[0].flags == 0);
    assert(p.crc_errors == 0 && p.length_errors == 0 && p.resyncs == 0);
}

static void test_parse_all_golden(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[8];
    uint8_t all[64];
    size_t n = 0;

    memcpy(&all[n], VEC_PING, sizeof(VEC_PING));
    n += sizeof(VEC_PING);
    memcpy(&all[n], VEC_STATUS_REQ, sizeof(VEC_STATUS_REQ));
    n += sizeof(VEC_STATUS_REQ);
    memcpy(&all[n], VEC_SET_SETTING, sizeof(VEC_SET_SETTING));
    n += sizeof(VEC_SET_SETTING);
    memcpy(&all[n], VEC_PING_RESP, sizeof(VEC_PING_RESP));
    n += sizeof(VEC_PING_RESP);

    pkt_parser_init(&p);
    assert(feed(&p, all, n, fr, 8) == 4);
    assert(fr[0].seq == 1 && fr[1].seq == 2 && fr[2].seq == 3 && fr[3].seq == 1);
    assert(fr[2].len == 4 && fr[2].payload[2] == 0x01 && fr[2].payload[3] == 0xF4);
    assert(fr[3].type == PKT_TYPE_RESPONSE);
}

static void test_parse_split_chunks(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];

    pkt_parser_init(&p);
    assert(feed(&p, VEC_PING, 4, fr, 4) == 0);
    assert(feed(&p, VEC_PING + 4, sizeof(VEC_PING) - 4, fr, 4) == 1);
}

static void test_parse_leading_garbage(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];
    const uint8_t junk[] = {0x00, 0xFF, 0x13};

    pkt_parser_init(&p);
    assert(feed(&p, junk, sizeof(junk), fr, 4) == 0);
    assert(feed(&p, VEC_PING, sizeof(VEC_PING), fr, 4) == 1);
    assert(p.resyncs == 3);
}

static void test_parse_sync_inside_payload(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];
    const uint8_t payload[] = {0x01, 0xA5, 0x5A, 0xA5, 0x5A};
    uint8_t wire[PKT_MAX_FRAME];
    size_t n = pkt_build(wire, sizeof(wire), PKT_TYPE_COMMAND, 9, payload, sizeof(payload));

    pkt_parser_init(&p);
    assert(feed(&p, wire, n, fr, 4) == 1);
    assert(fr[0].len == sizeof(payload));
    assert(memcmp(fr[0].payload, payload, sizeof(payload)) == 0);
    assert(p.crc_errors == 0);
}

static void test_parse_bad_crc_then_valid(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];
    uint8_t bad[sizeof(VEC_PING)];
    uint8_t stream[sizeof(VEC_PING) + sizeof(VEC_STATUS_REQ)];

    memcpy(bad, VEC_PING, sizeof(bad));
    bad[sizeof(bad) - 1] ^= 0xFF;
    memcpy(stream, bad, sizeof(bad));
    memcpy(stream + sizeof(bad), VEC_STATUS_REQ, sizeof(VEC_STATUS_REQ));

    pkt_parser_init(&p);
    assert(feed(&p, stream, sizeof(stream), fr, 4) == 1);
    assert(fr[0].seq == 2);
    assert(p.crc_errors == 1);
}

static void test_parse_oversize_length(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];
    const uint8_t bogus[] = {PKT_SYNC0, PKT_SYNC1, 0x00, PKT_MAX_PAYLOAD + 1, 0x01, 0x01};
    uint8_t stream[sizeof(bogus) + sizeof(VEC_PING)];

    memcpy(stream, bogus, sizeof(bogus));
    memcpy(stream + sizeof(bogus), VEC_PING, sizeof(VEC_PING));

    pkt_parser_init(&p);
    assert(feed(&p, stream, sizeof(stream), fr, 4) == 1);
    assert(p.length_errors == 1);
}

static void test_parse_truncated_waits(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];

    pkt_parser_init(&p);
    assert(feed(&p, VEC_SET_SETTING, sizeof(VEC_SET_SETTING) - 1, fr, 4) == 0);
    assert(feed(&p, VEC_SET_SETTING + sizeof(VEC_SET_SETTING) - 1, 1, fr, 4) == 1);
}

static void test_parse_half_sync_at_chunk_end(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];
    const uint8_t lead[] = {0x00, PKT_SYNC0};

    pkt_parser_init(&p);
    assert(feed(&p, lead, sizeof(lead), fr, 4) == 0);
    assert(feed(&p, VEC_PING + 1, sizeof(VEC_PING) - 1, fr, 4) == 1);
}

/** A false-sync frame hides a real frame inside it: both must be recovered, and the buffer must
 *  never overflow even though the false frame claims the maximum length. */
static void test_parse_real_frame_inside_false_frame(void)
{
    pkt_parser_t p;
    pkt_frame_t fr[4];
    uint8_t stream[PKT_HEADER_LEN + sizeof(VEC_PING) + PKT_MAX_FRAME];
    size_t n = 0;

    stream[n++] = PKT_SYNC0;
    stream[n++] = PKT_SYNC1;
    stream[n++] = 0x00;
    stream[n++] = PKT_MAX_PAYLOAD; /* claims 64 bytes of payload */
    stream[n++] = 0x01;
    stream[n++] = 0x01;
    memcpy(&stream[n], VEC_PING, sizeof(VEC_PING)); /* real frame, then padding */
    n += sizeof(VEC_PING);
    memset(&stream[n], 0x00, PKT_MAX_FRAME);
    n += PKT_MAX_FRAME;

    pkt_parser_init(&p);
    assert(feed(&p, stream, n, fr, 4) == 1);
    assert(fr[0].seq == 1 && fr[0].payload[0] == PKT_CMD_PING);
    assert(p.crc_errors == 1);
}

static void test_parse_two_frames_after_one_failure(void)
{
    /* One push can complete two frames (the second was hidden inside a false frame). */
    pkt_parser_t p;
    pkt_frame_t fr[4];
    uint8_t stream[PKT_MAX_FRAME + 16];
    size_t n = 0;

    stream[n++] = PKT_SYNC0;
    stream[n++] = PKT_SYNC1;
    stream[n++] = 0x00;
    stream[n++] = 0x10; /* claims 16 payload bytes: total 24 */
    stream[n++] = 0x01;
    stream[n++] = 0x01;
    memcpy(&stream[n], VEC_PING, sizeof(VEC_PING));
    n += sizeof(VEC_PING);
    memcpy(&stream[n], VEC_STATUS_REQ, sizeof(VEC_STATUS_REQ));
    n += sizeof(VEC_STATUS_REQ);
    memset(&stream[n], 0x00, 24U - n); /* pad so the false frame's 24 bytes complete */
    n = 24;

    pkt_parser_init(&p);
    assert(feed(&p, stream, n, fr, 4) == 2);
    assert(fr[0].seq == 1 && fr[1].seq == 2);
}

static void test_push_full_reports_false(void)
{
    pkt_parser_t p;
    size_t accepted = 0;

    pkt_parser_init(&p);
    /* Without draining, the buffer fills and push refuses further bytes. */
    for (size_t i = 0; i < PKT_MAX_FRAME + 4U; i++)
    {
        if (pkt_parser_push(&p, 0x00))
        {
            accepted++;
        }
    }
    assert(accepted == PKT_MAX_FRAME);
}

/* ------------------------------------------------------------------ */
/* Main                                                                */
/* ------------------------------------------------------------------ */

static void test_can_tlm_pack(void)
{
    /* GNSS-style frame: src 6, op 0x301, ts 0x01020304, 3 data bytes. */
    const uint8_t data[] = {0xAA, 0xBB, 0xCC};
    const uint8_t want[] = {PKT_TLM_CAN_FRAME, 0x06, 0x03, 0x01, 0x01, 0x02, 0x03, 0x04,
                            0xAA, 0xBB, 0xCC};
    uint8_t out[PKT_MAX_PAYLOAD];

    assert(pkt_can_tlm_pack(out, sizeof(out), 6, 0x301, 0x01020304U, data, 3) == sizeof(want));
    assert(memcmp(out, want, sizeof(want)) == 0);

    /* Too-small destination is rejected. */
    assert(pkt_can_tlm_pack(out, 10, 6, 0x301, 0, data, 3) == 0);

    /* Oversize data is truncated to the maximum, never overrun. */
    uint8_t big[64];
    memset(big, 0x5A, sizeof(big));
    assert(pkt_can_tlm_pack(out, sizeof(out), 1, 2, 3, big, sizeof(big)) == PKT_MAX_PAYLOAD);

    /* Empty payload is fine. */
    assert(pkt_can_tlm_pack(out, sizeof(out), 1, 2, 3, NULL, 0) == PKT_CAN_TLM_HDR_LEN);
}

int main(void)
{
    test_can_tlm_pack();
    test_crc();
    test_build_golden();
    test_build_limits();
    test_status_pack();
    test_parse_single();
    test_parse_all_golden();
    test_parse_split_chunks();
    test_parse_leading_garbage();
    test_parse_sync_inside_payload();
    test_parse_bad_crc_then_valid();
    test_parse_oversize_length();
    test_parse_truncated_waits();
    test_parse_half_sync_at_chunk_end();
    test_parse_real_frame_inside_false_frame();
    test_parse_two_frames_after_one_failure();
    test_push_full_reports_false();

    printf("test_packet_link: all tests passed\n");
    return 0;
}

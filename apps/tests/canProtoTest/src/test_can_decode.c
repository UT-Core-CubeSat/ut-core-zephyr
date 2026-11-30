/**
 * @file test_can_decode.c
 * @brief Tests for can_decode(): unpacking the ID, copying the payload, and
 *        rejecting frames whose length doesn't match the opcode.
 *
 * Built with CONFIG_CAN_FD_MODE=y, the same as CDH and GNSS.
 */
#include <errno.h>
#include <string.h>
#include <zephyr/ztest.h>
#include "common/can_proto.h"

/* A frame from GNSS to CDH with `len` payload bytes 0x10, 0x11, 0x12, ... */
static struct can_frame make_frame(uint16_t op, uint8_t len)
{
    struct can_frame f = {0};

    f.id = CAN_ID_FULL(3, GNSS_ID, CDH_ID, op);
    f.flags = CAN_FRAME_IDE | (len > 8 ? CAN_FRAME_FDF : 0);
    f.dlc = can_bytes_to_dlc(len);
    for (uint8_t i = 0; i < len; i++) {
        f.data[i] = 0x10 + i;
    }
    return f;
}

ZTEST_SUITE(can_decode, NULL, NULL, NULL, NULL, NULL);

ZTEST(can_decode, test_valid_frame_decodes_every_field)
{
    struct can_frame f = make_frame(OP_SET_WHEEL_RPM, 4);
    can_packet_t pkt;

    zassert_ok(can_decode(&f, &pkt));
    zassert_equal(pkt.priority, 3);
    zassert_equal(pkt.src, GNSS_ID);
    zassert_equal(pkt.dst, CDH_ID);
    zassert_equal(pkt.op, OP_SET_WHEEL_RPM);
    zassert_equal(pkt.dlc, 4);

    static const uint8_t expected[4] = {0x10, 0x11, 0x12, 0x13};

    zassert_mem_equal(pkt.data, expected, sizeof(expected));
}

/* Every opcode decodes successfully when its frame has the opcode's own length. */
ZTEST(can_decode, test_every_opcode_decodes_at_its_own_length)
{
    for (uint32_t op = 0; op <= OP_MAX; op++) {
        uint8_t len = can_op_len(op);

        if (len == 0) {
            continue;
        }

        struct can_frame f = make_frame(op, len);
        can_packet_t pkt;

        zassert_ok(can_decode(&f, &pkt), "opcode 0x%03X with %u bytes", op, len);
        zassert_equal(pkt.dlc, len, "opcode 0x%03X", op);
    }
}

/* A frame's dlc field is a DLC code, not a byte count. For CAN FD, code 9
 * means 12 bytes; pkt.dlc holds the byte count. */
ZTEST(can_decode, test_dlc_code_is_converted_to_bytes)
{
    struct can_frame f = make_frame(OP_GNSS_POS, 12);
    can_packet_t pkt;

    zassert_equal(f.dlc, 9, "12 bytes is DLC code 9");
    zassert_ok(can_decode(&f, &pkt));
    zassert_equal(pkt.dlc, 12, "pkt.dlc is the byte count");
    zassert_equal(pkt.data[11], 0x10 + 11, "all 12 bytes were copied");
}

/* Bytes past the payload are always 0, never left over from an earlier frame. */
ZTEST(can_decode, test_bytes_past_the_payload_are_zero)
{
    struct can_frame f = make_frame(OP_HEARTBEAT, 2);
    can_packet_t pkt;

    memset(&pkt, 0xEE, sizeof(pkt));
    zassert_ok(can_decode(&f, &pkt));

    for (size_t i = 2; i < sizeof(pkt.data); i++) {
        zassert_equal(pkt.data[i], 0, "byte %zu should be 0", i);
    }
}

ZTEST(can_decode, test_wrong_length_is_rejected_and_counted)
{
    can_packet_t pkt;
    uint32_t before = can_proto_rx_len_error_count();

    struct can_frame too_short = make_frame(OP_SET_WHEEL_RPM, 2); /* needs 4 */
    struct can_frame too_long = make_frame(OP_SET_WHEEL_RPM, 8);

    zassert_equal(can_decode(&too_short, &pkt), -EMSGSIZE);
    zassert_equal(can_decode(&too_long, &pkt), -EMSGSIZE);
    zassert_equal(can_proto_rx_len_error_count(), before + 2, "each rejection is counted");
}

ZTEST(can_decode, test_unknown_opcode_is_rejected)
{
    struct can_frame f = make_frame(0x7FF, 2);
    can_packet_t pkt;

    zassert_equal(can_decode(&f, &pkt), -EMSGSIZE);
}

/* The ID fields are still filled in when a frame is rejected, so the
 * caller can log who sent the bad frame. */
ZTEST(can_decode, test_fields_are_filled_even_when_rejected)
{
    struct can_frame f = make_frame(OP_SET_WHEEL_RPM, 2);
    can_packet_t pkt = {0};

    zassert_equal(can_decode(&f, &pkt), -EMSGSIZE);
    zassert_equal(pkt.src, GNSS_ID);
    zassert_equal(pkt.dst, CDH_ID);
    zassert_equal(pkt.op, OP_SET_WHEEL_RPM);
}

/* More than 8 bytes is only allowed in a CAN FD frame. */
ZTEST(can_decode, test_long_frame_without_fd_flag_is_rejected)
{
    struct can_frame f = make_frame(OP_GNSS_POS, 12);
    can_packet_t pkt;

    f.flags &= ~CAN_FRAME_FDF;
    zassert_equal(can_decode(&f, &pkt), -EMSGSIZE);
}

/* Every DLC code, 0 to 15, stays inside the packet. Guard bytes placed right
 * after the packet show whether can_decode() ever wrote past the end. */
ZTEST(can_decode, test_any_dlc_code_stays_within_the_packet)
{
    for (uint8_t dlc = 0; dlc <= 15; dlc++) {
        struct can_frame f = make_frame(OP_HEARTBEAT, 0);
        struct {
            can_packet_t pkt;
            uint8_t guard[16];
        } dst;

        memset(f.data, 0xC3, sizeof(f.data));
        f.dlc = dlc;
        f.flags |= CAN_FRAME_FDF;
        memset(&dst, 0, sizeof(dst));
        memset(dst.guard, 0xA5, sizeof(dst.guard));

        (void)can_decode(&f, &dst.pkt);

        for (size_t i = 0; i < sizeof(dst.guard); i++) {
            zassert_equal(dst.guard[i], 0xA5, "dlc %u: wrote past the packet (guard byte %zu)", dlc, i);
        }
        zassert_true(dst.pkt.dlc <= sizeof(dst.pkt.data), "dlc %u: pkt.dlc %u is too big", dlc, dst.pkt.dlc);
    }
}

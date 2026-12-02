/**
 * @file test_can_id.c
 * @brief Tests for the 29-bit CAN ID: packing with CAN_ID_FULL() and
 *        unpacking with the CAN_ID_PRIO/SRC/DST/OP() field macros.
 *
 * ID layout (common/can_proto.h):
 *   [28:26] priority | [25:21] src | [20:16] dst | [15:4] opcode | [3:0] reserved, 0
 */
#include <zephyr/ztest.h>
#include "common/can_proto.h"

/* Bits [3:0], which must always be 0. */
#define RESERVED_BITS 0x0000000FU

ZTEST_SUITE(can_id, NULL, NULL, NULL, NULL, NULL);

/* A known ID, worked out by hand, so the test doesn't just check the code against itself. */
ZTEST(can_id, test_cdh_heartbeat_has_the_expected_id)
{
    /* priority 3, src CDH 0x01, dst broadcast 0x1F, opcode OP_HEARTBEAT 0x001:
     * 3<<26 = 0x0C000000, 0x01<<21 = 0x00200000, 0x1F<<16 = 0x001F0000, 0x001<<4 = 0x00000010 */
    zassert_equal(CAN_ID_FULL(3, CDH_ID, CAN_BROADCAST, OP_HEARTBEAT), 0x0C3F0010U);
}

/* Each field at its maximum, with the others at 0, lands in exactly its own bits. */
ZTEST(can_id, test_each_field_lands_in_its_own_bits)
{
    zassert_equal(CAN_ID_FULL(7, 0, 0, 0),     0x1C000000U, "priority is bits 28:26");
    zassert_equal(CAN_ID_FULL(0, 0x1F, 0, 0),  0x03E00000U, "src is bits 25:21");
    zassert_equal(CAN_ID_FULL(0, 0, 0x1F, 0),  0x001F0000U, "dst is bits 20:16");
    zassert_equal(CAN_ID_FULL(0, 0, 0, 0xFFF), 0x0000FFF0U, "opcode is bits 15:4");

    uint32_t all_max = CAN_ID_FULL(7, 0x1F, 0x1F, 0xFFF);

    zassert_equal(all_max, 0x1FFFFFF0U);
    zassert_equal(all_max & RESERVED_BITS, 0, "reserved bits 3:0 must stay 0");
    zassert_true(all_max <= CAN_EXT_ID_MASK, "the ID must fit in 29 bits");
}

/* Out-of-range values are cut down to the field's width without any error, so
 * a bad value silently becomes a different, valid one. This documents that. */
ZTEST(can_id, test_out_of_range_values_are_masked)
{
    zassert_equal(CAN_PRIO(9),      CAN_PRIO(1),        "priority 9 becomes 1");
    zassert_equal(CAN_SRC(0x21),    CAN_SRC(CDH_ID),    "src 0x21 becomes CDH (0x01)");
    zassert_equal(CAN_DST(0x25),    CAN_DST(MOTOR_ID),  "dst 0x25 becomes MOTOR (0x05)");
    zassert_equal(CAN_DST(0xFF),    CAN_DST(CAN_BROADCAST), "dst 0xFF becomes broadcast (0x1F)");
    zassert_equal(CAN_OP(0x1001),   CAN_OP(OP_HEARTBEAT), "opcode 0x1001 becomes 0x001");

    /* Even with every argument far out of range, nothing reaches the reserved bits or past bit 28. */
    uint32_t id = CAN_ID_FULL(0xFF, 0xFFFF, 0xFFFF, 0xFFFF);

    zassert_equal(id & RESERVED_BITS, 0, "out-of-range fields must not reach the reserved bits");
    zassert_true(id <= CAN_EXT_ID_MASK, "the ID must still fit in 29 bits");
}

/* Node IDs are now 5 bits. Every node must fit, must not collide with
 * broadcast, and must be unique. */
ZTEST(can_id, test_node_ids_fit_in_five_bits_and_are_unique)
{
    static const uint8_t nodes[] = {
        CDH_ID, EPS_ID, COMMS_ID, ADCS_ID, MOTOR_ID, GNSS_ID, STAR_ID, SOLAR_ID, GROUND_ID,
    };

    for (size_t i = 0; i < ARRAY_SIZE(nodes); i++) {
        zassert_true(nodes[i] <= 0x1F, "node 0x%02X does not fit in 5 bits", nodes[i]);
        zassert_not_equal(nodes[i], CAN_BROADCAST, "node 0x%02X is the broadcast ID", nodes[i]);
        for (size_t j = i + 1; j < ARRAY_SIZE(nodes); j++) {
            zassert_not_equal(nodes[i], nodes[j], "two nodes share ID 0x%02X", nodes[i]);
        }
    }
}

/* Hand-picked values: all zeros, all maximums, real messages, and mixed
 * values that would show up if two fields were swapped or a shift was off by one. */
ZTEST(can_id, test_round_trip_edge_cases)
{
    static const struct {
        uint8_t prio, src, dst;
        uint16_t op;
    } cases[] = {
        {0, 0x00, 0x00, 0x000},
        {7, 0x1F, 0x1F, 0xFFF},
        {3, CDH_ID, CAN_BROADCAST, OP_HEARTBEAT},
        {1, ADCS_ID, MOTOR_ID, OP_SET_WHEEL_RPM},
        {2, GNSS_ID, CDH_ID, OP_GNSS_POS},
        {5, 0x15, 0x0A, 0xA5A},
        {4, 0x10, 0x01, 0x800},
    };

    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        uint32_t id = CAN_ID_FULL(cases[i].prio, cases[i].src, cases[i].dst, cases[i].op);

        zassert_equal(CAN_ID_PRIO(id), cases[i].prio, "case %zu: priority", i);
        zassert_equal(CAN_ID_SRC(id),  cases[i].src,  "case %zu: src", i);
        zassert_equal(CAN_ID_DST(id),  cases[i].dst,  "case %zu: dst", i);
        zassert_equal(CAN_ID_OP(id),   cases[i].op,   "case %zu: opcode", i);
    }
}

/* Every possible value of each field, one field at a time, with the other
 * fields set to nonzero values so a bleed between neighboring fields shows up. */
ZTEST(can_id, test_round_trip_every_value_of_each_field)
{
    for (uint32_t prio = 0; prio <= 7; prio++) {
        uint32_t id = CAN_ID_FULL(prio, 0x15, 0x0A, 0x5A5);

        zassert_equal(CAN_ID_PRIO(id), prio, "priority %u", prio);
        zassert_equal(CAN_ID_SRC(id), 0x15, "priority %u disturbed src", prio);
    }

    for (uint32_t src = 0; src <= 0x1F; src++) {
        uint32_t id = CAN_ID_FULL(5, src, 0x0A, 0x5A5);

        zassert_equal(CAN_ID_SRC(id), src, "src 0x%02X", src);
        zassert_equal(CAN_ID_PRIO(id), 5, "src 0x%02X disturbed priority", src);
        zassert_equal(CAN_ID_DST(id), 0x0A, "src 0x%02X disturbed dst", src);
    }

    for (uint32_t dst = 0; dst <= 0x1F; dst++) {
        uint32_t id = CAN_ID_FULL(5, 0x15, dst, 0x5A5);

        zassert_equal(CAN_ID_DST(id), dst, "dst 0x%02X", dst);
        zassert_equal(CAN_ID_SRC(id), 0x15, "dst 0x%02X disturbed src", dst);
        zassert_equal(CAN_ID_OP(id), 0x5A5, "dst 0x%02X disturbed opcode", dst);
    }

    for (uint32_t op = 0; op <= OP_MAX; op++) {
        uint32_t id = CAN_ID_FULL(5, 0x15, 0x0A, op);

        zassert_equal(CAN_ID_OP(id), op, "opcode 0x%03X", op);
        zassert_equal(CAN_ID_DST(id), 0x0A, "opcode 0x%03X disturbed dst", op);
        zassert_equal(id & RESERVED_BITS, 0, "opcode 0x%03X reached the reserved bits", op);
    }
}

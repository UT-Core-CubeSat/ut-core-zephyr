/**
 * @file test_can_filter.c
 * @brief Tests for the receive filters that can_setup() installs: one for
 *        frames addressed to this board and one for broadcasts.
 *
 * Uses Zephyr's own can_frame_matches_filter(), the same check the CAN
 * drivers make, so this tests real filter behavior, not just the mask math.
 */
#include <zephyr/ztest.h>
#include "common/can_proto.h"

#define MY_ID CDH_ID

/* Built the same way can_setup() builds them in common/can_proto.c. */
static const struct can_filter to_me = {
    .id = CAN_DST(MY_ID),
    .mask = CAN_DST_MASK_29,
    .flags = CAN_FILTER_IDE,
};

static const struct can_filter bcast = {
    .id = CAN_DST(CAN_BROADCAST),
    .mask = CAN_DST_MASK_29,
    .flags = CAN_FILTER_IDE,
};

static struct can_frame frame_with_id(uint32_t id)
{
    struct can_frame f = {0};

    f.id = id;
    f.flags = CAN_FRAME_IDE;
    f.dlc = 2;
    return f;
}

/* True if either of the board's filters would let this frame through. */
static bool accepted(uint32_t id)
{
    struct can_frame f = frame_with_id(id);

    return can_frame_matches_filter(&f, &to_me) || can_frame_matches_filter(&f, &bcast);
}

ZTEST_SUITE(can_filter, NULL, NULL, NULL, NULL, NULL);

ZTEST(can_filter, test_mask_covers_only_the_destination)
{
    zassert_equal(CAN_DST_MASK_29, 0x001F0000U, "mask is bits 20:16");
}

ZTEST(can_filter, test_frame_to_me_passes_only_the_to_me_filter)
{
    struct can_frame f = frame_with_id(CAN_ID_FULL(3, GNSS_ID, MY_ID, OP_GNSS_TIME));

    zassert_true(can_frame_matches_filter(&f, &to_me));
    zassert_false(can_frame_matches_filter(&f, &bcast));
}

ZTEST(can_filter, test_broadcast_passes_only_the_broadcast_filter)
{
    struct can_frame f = frame_with_id(CAN_ID_FULL(3, GNSS_ID, CAN_BROADCAST, OP_HEARTBEAT));

    zassert_true(can_frame_matches_filter(&f, &bcast));
    zassert_false(can_frame_matches_filter(&f, &to_me));
}

/* Out of all 32 destinations, only this board's ID and broadcast get through. */
ZTEST(can_filter, test_only_my_id_and_broadcast_are_accepted)
{
    for (uint32_t dst = 0; dst <= 0x1F; dst++) {
        bool should_pass = (dst == MY_ID) || (dst == CAN_BROADCAST);

        zassert_equal(accepted(CAN_ID_FULL(3, GNSS_ID, dst, OP_SET_LED)), should_pass,
                      "dst 0x%02X", dst);
    }
}

/* Priority, source, and opcode must not affect filtering. */
ZTEST(can_filter, test_other_fields_do_not_affect_filtering)
{
    for (uint32_t prio = 0; prio <= 7; prio++) {
        zassert_true(accepted(CAN_ID_FULL(prio, GNSS_ID, MY_ID, OP_SET_LED)), "prio %u", prio);
        zassert_false(accepted(CAN_ID_FULL(prio, GNSS_ID, MOTOR_ID, OP_SET_LED)), "prio %u", prio);
    }
    for (uint32_t src = 0; src <= 0x1F; src++) {
        zassert_true(accepted(CAN_ID_FULL(3, src, MY_ID, OP_SET_LED)), "src 0x%02X", src);
        zassert_false(accepted(CAN_ID_FULL(3, src, MOTOR_ID, OP_SET_LED)), "src 0x%02X", src);
    }
    for (uint32_t op = 0; op <= OP_MAX; op++) {
        zassert_true(accepted(CAN_ID_FULL(3, GNSS_ID, MY_ID, op)), "opcode 0x%03X", op);
        zassert_false(accepted(CAN_ID_FULL(3, GNSS_ID, MOTOR_ID, op)), "opcode 0x%03X", op);
    }
}

/* Frames with 11-bit IDs are not part of our protocol and must be ignored. */
ZTEST(can_filter, test_standard_id_frames_are_ignored)
{
    struct can_frame f = frame_with_id(CAN_DST(MY_ID) & CAN_STD_ID_MASK);

    f.flags = 0; /* standard 11-bit ID */
    zassert_false(can_frame_matches_filter(&f, &to_me));
    zassert_false(can_frame_matches_filter(&f, &bcast));
}

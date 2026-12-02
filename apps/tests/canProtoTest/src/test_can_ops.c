/**
 * @file test_can_ops.c
 * @brief Tests for the opcode registry in common/ops.h and the fixed
 *        payload length each opcode is given by can_op_len().
 */
#include <zephyr/ztest.h>
#include "common/can_proto.h"

/* Every opcode in ops.h. When you add an opcode there, add it here too;
 * test_list_matches_can_op_len fails as a reminder if you don't. */
static const uint16_t all_ops[] = {
    OP_HEARTBEAT, OP_PING, OP_PONG, OP_BUTTON,
    OP_SET_LED, OP_SET_MODE, OP_REBOOT, OP_SET_PWR_STATE, OP_GET_POS, OP_SET_UPDATE_RATE,
    OP_SET_WHEEL_RPM, OP_SET_MAG_DIPOLE, OP_SET_EPS_LOAD,
    OP_RESP_SET_PWR_STATE, OP_RESP_GET_POS, OP_RESP_SET_UPDATE_RATE,
    OP_RESP_SET_WHEEL_RPM, OP_RESP_SET_MAG_DIPOLE, OP_RESP_SET_EPS_LOAD,
    OP_GNSS_POS, OP_GNSS_VEL, OP_GNSS_TIME,
    OP_MOTOR_WHEEL_RPM, OP_ADCS_WHEEL_RPM, OP_ADCS_MTQ_DIPOLE,
    OP_SOH_GNSS, OP_SOH_SOLAR, OP_SOH_MOTOR, OP_ADCS_SOH_ATTITUDE,
    OP_SOH_CORE, OP_SOH_CAN_STATS,
};

/* Lengths a CAN or CAN FD frame can actually have (one per DLC code above 0). */
static bool is_valid_frame_length(uint8_t len)
{
    static const uint8_t valid[] = {2, 4, 8, 12, 16, 20, 24, 32, 48, 64};

    for (size_t i = 0; i < ARRAY_SIZE(valid); i++) {
        if (len == valid[i]) {
            return true;
        }
    }
    return false;
}

ZTEST_SUITE(can_ops, NULL, NULL, NULL, NULL, NULL);

ZTEST(can_ops, test_every_opcode_has_a_valid_length)
{
    for (size_t i = 0; i < ARRAY_SIZE(all_ops); i++) {
        uint8_t len = can_op_len(all_ops[i]);

        zassert_true(is_valid_frame_length(len),
                     "opcode 0x%03X has length %u (must be 2, 4, 8, or an FD length)",
                     all_ops[i], len);
    }
}

ZTEST(can_ops, test_opcodes_are_unique_and_fit_in_12_bits)
{
    for (size_t i = 0; i < ARRAY_SIZE(all_ops); i++) {
        zassert_true(all_ops[i] <= OP_MAX, "opcode 0x%X is wider than 12 bits", all_ops[i]);
        for (size_t j = i + 1; j < ARRAY_SIZE(all_ops); j++) {
            zassert_not_equal(all_ops[i], all_ops[j], "opcode 0x%03X is used twice", all_ops[i]);
        }
    }
}

/* Every opcode with a length in can_op_len() must also be in all_ops above. */
ZTEST(can_ops, test_list_matches_can_op_len)
{
    size_t with_length = 0;

    for (uint32_t op = 0; op <= OP_MAX; op++) {
        if (can_op_len(op) != 0) {
            with_length++;
        }
    }

    zassert_equal(with_length, ARRAY_SIZE(all_ops),
                  "can_op_len() knows %zu opcodes but this test lists %zu: "
                  "add new opcodes to all_ops", with_length, ARRAY_SIZE(all_ops));
}

ZTEST(can_ops, test_unknown_opcodes_have_no_length)
{
    static const uint16_t unknown[] = {0x000, 0x0FF, 0x1FF, 0x2FF, 0x7FF, OP_MAX};

    for (size_t i = 0; i < ARRAY_SIZE(unknown); i++) {
        zassert_equal(can_op_len(unknown[i]), 0, "opcode 0x%03X should be unknown", unknown[i]);
    }
}

/* A response is its command plus 0x100, so commands (0x1xx) answer with 0x2xx. */
ZTEST(can_ops, test_responses_are_command_plus_0x100)
{
    static const struct {
        uint16_t cmd, resp;
    } pairs[] = {
        {OP_SET_PWR_STATE,   OP_RESP_SET_PWR_STATE},
        {OP_GET_POS,         OP_RESP_GET_POS},
        {OP_SET_UPDATE_RATE, OP_RESP_SET_UPDATE_RATE},
        {OP_SET_WHEEL_RPM,   OP_RESP_SET_WHEEL_RPM},
        {OP_SET_MAG_DIPOLE,  OP_RESP_SET_MAG_DIPOLE},
        {OP_SET_EPS_LOAD,    OP_RESP_SET_EPS_LOAD},
    };

    zassert_equal(OP_RESP(0x104), 0x204, "the hand-worked example");

    for (size_t i = 0; i < ARRAY_SIZE(pairs); i++) {
        zassert_equal(pairs[i].resp, pairs[i].cmd + 0x100, "pair %zu", i);
        zassert_equal(pairs[i].cmd >> 8, 0x1, "pair %zu: command 0x%03X is not 0x1xx", i, pairs[i].cmd);
        zassert_equal(pairs[i].resp >> 8, 0x2, "pair %zu: response 0x%03X is not 0x2xx", i, pairs[i].resp);
    }
}

/* Every opcode belongs to one of the five categories, 0x0xx through 0x4xx. */
ZTEST(can_ops, test_every_opcode_is_in_a_known_category)
{
    for (size_t i = 0; i < ARRAY_SIZE(all_ops); i++) {
        zassert_true((all_ops[i] >> 8) <= 0x4, "opcode 0x%03X is outside 0x0xx-0x4xx", all_ops[i]);
    }
}

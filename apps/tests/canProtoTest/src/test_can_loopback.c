/**
 * @file test_can_loopback.c
 * @brief Tests can_setup() and the can_send*() functions end to end through
 *        native_sim's software CAN controller in loopback mode, where every
 *        frame sent is also received by the same controller.
 *
 * Loopback mode never fails to send, so these tests can't check behavior when
 * no other board acknowledges a frame; that needs real hardware.
 */
#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/ztest.h>
#include "common/can_proto.h"

#define MY_ID   CDH_ID
#define PRIO    3
#define RX_WAIT K_MSEC(100) /* frames are delivered by a driver thread, not instantly */

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(test_rxq, 8);

static int setup_err;

/* Runs once before the suite. can_setup() installs the receive filters, so it
 * must run only once or every frame would be delivered twice. */
static void *suite_setup(void)
{
    setup_err = can_setup(can_dev, MY_ID, &test_rxq, NULL);
    if (setup_err == 0) {
        /* can_setup() starts in normal FD mode; add loopback so we receive our own frames. */
        can_stop(can_dev);
        setup_err = can_set_mode(can_dev, CAN_MODE_LOOPBACK | CAN_MODE_FD);
    }
    if (setup_err == 0) {
        setup_err = can_start(can_dev);
    }
    return NULL;
}

/* Runs before each test, so no test sees frames left over from another. */
static void before_each(void *fixture)
{
    ARG_UNUSED(fixture);
    k_msgq_purge(&test_rxq);
}

ZTEST_SUITE(can_loopback, NULL, suite_setup, before_each, NULL, NULL);

/* Receive one raw frame, or fail the test if none arrives. */
static struct can_frame receive_raw(void)
{
    struct can_frame rx = {0};

    zassert_ok(k_msgq_get(&test_rxq, &rx, RX_WAIT), "expected a frame but none arrived");
    return rx;
}

/* Receive one frame and decode it, failing the test if it doesn't decode. */
static can_packet_t receive_one(void)
{
    struct can_frame rx = receive_raw();
    can_packet_t pkt = {0};

    zassert_ok(can_decode(&rx, &pkt), "received frame failed to decode");
    return pkt;
}

static void assert_nothing_more_arrives(void)
{
    struct can_frame extra;

    zassert_equal(k_msgq_get(&test_rxq, &extra, RX_WAIT), -EAGAIN, "an extra frame arrived");
}

ZTEST(can_loopback, test_setup_succeeds)
{
    zassert_true(device_is_ready(can_dev));
    zassert_ok(setup_err, "can_setup() or switching to loopback failed");
}

ZTEST(can_loopback, test_frame_to_me_arrives_once_and_decodes)
{
    zassume_ok(setup_err);

    /* Wheel RPM command: motor 2, +1500 RPM (0x05DC) big-endian, 4th byte unused. */
    zassert_ok(can_send4(can_dev, ADCS_ID, MY_ID, OP_SET_WHEEL_RPM, PRIO, 2, 0x05, 0xDC, 0));

    can_packet_t pkt = receive_one();

    zassert_equal(pkt.priority, PRIO);
    zassert_equal(pkt.src, ADCS_ID);
    zassert_equal(pkt.dst, MY_ID);
    zassert_equal(pkt.op, OP_SET_WHEEL_RPM);
    zassert_equal(pkt.dlc, 4);
    zassert_equal(pkt.data[0], 2, "payload byte 0 is data, not the source");
    zassert_equal(pkt.data[1], 0x05);
    zassert_equal(pkt.data[2], 0xDC);

    assert_nothing_more_arrives(); /* delivered exactly once */
}

ZTEST(can_loopback, test_broadcast_arrives)
{
    zassume_ok(setup_err);

    zassert_ok(can_send2(can_dev, EPS_ID, CAN_BROADCAST, OP_HEARTBEAT, PRIO, 0, 0));

    can_packet_t pkt = receive_one();

    zassert_equal(pkt.dst, CAN_BROADCAST);
    zassert_equal(pkt.op, OP_HEARTBEAT);
    zassert_equal(pkt.dlc, 2);
}

ZTEST(can_loopback, test_frame_for_another_board_is_filtered_out)
{
    zassume_ok(setup_err);

    zassert_ok(can_send4(can_dev, ADCS_ID, MOTOR_ID, OP_SET_WHEEL_RPM, PRIO, 1, 0, 0, 0));
    /* Then a broadcast, which should arrive, to prove the bus is working and
     * the first frame was filtered out rather than just slow. */
    zassert_ok(can_send2(can_dev, ADCS_ID, CAN_BROADCAST, OP_HEARTBEAT, PRIO, 0, 0));

    can_packet_t pkt = receive_one();

    zassert_equal(pkt.dst, CAN_BROADCAST, "the frame addressed to MOTOR got through the filter");
    assert_nothing_more_arrives();
}

/* A 12-byte GNSS position goes out as a CAN FD frame and arrives intact. */
ZTEST(can_loopback, test_fd_frame_arrives_with_all_12_bytes)
{
    zassume_ok(setup_err);

    uint8_t pos[12];

    can_put_be32(&pos[0], 404000000);    /* latitude  40.4 N */
    can_put_be32(&pos[4], -1110000000);  /* longitude 111.0 W */
    can_put_be32(&pos[8], 128000);       /* altitude  1280 m */
    zassert_ok(can_send12(can_dev, GNSS_ID, MY_ID, OP_GNSS_POS, PRIO, pos));

    struct can_frame rx = receive_raw();

    zassert_true(rx.flags & CAN_FRAME_FDF, "a 12-byte frame must be sent as CAN FD");
    zassert_equal(rx.dlc, 9, "12 bytes is DLC code 9");

    can_packet_t pkt = {0};

    zassert_ok(can_decode(&rx, &pkt));
    zassert_equal(pkt.dlc, 12);
    zassert_equal(can_get_be32(&pkt.data[0]), 404000000);
    zassert_equal(can_get_be32(&pkt.data[4]), -1110000000);
    zassert_equal(can_get_be32(&pkt.data[8]), 128000);
}

/* A frame whose length doesn't match the opcode is refused before it is sent. */
ZTEST(can_loopback, test_wrong_length_is_rejected_and_not_sent)
{
    zassume_ok(setup_err);

    zassert_equal(can_send2(can_dev, ADCS_ID, MY_ID, OP_SET_WHEEL_RPM, PRIO, 0, 0), -EINVAL,
                  "OP_SET_WHEEL_RPM needs 4 bytes, not 2");
    zassert_equal(can_send2(can_dev, ADCS_ID, MY_ID, 0x7FF, PRIO, 0, 0), -EINVAL,
                  "unknown opcodes have no valid length");
    zassert_equal(can_send_frame(can_dev, ADCS_ID, MY_ID, OP_HEARTBEAT, PRIO, NULL, 2), -EINVAL,
                  "NULL data must be rejected");

    assert_nothing_more_arrives();
}

ZTEST(can_loopback, test_successful_sends_count_no_errors)
{
    zassume_ok(setup_err);

    uint32_t before = can_proto_tx_error_count();

    for (uint8_t i = 0; i < 3; i++) {
        zassert_ok(can_send2(can_dev, GNSS_ID, MY_ID, OP_SET_LED, PRIO, i, 0));
        (void)receive_one();
    }

    zassert_equal(can_proto_tx_error_count(), before, "successful sends were counted as errors");
}

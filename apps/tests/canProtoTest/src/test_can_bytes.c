/**
 * @file test_can_bytes.c
 * @brief Tests for can_put_be32() and can_get_be32(), which pack signed
 *        32-bit values (latitude, longitude, altitude, velocity) into a
 *        payload big-endian: most significant byte first.
 */
#include <string.h>
#include <zephyr/ztest.h>
#include "common/can_proto.h"

ZTEST_SUITE(can_bytes, NULL, NULL, NULL, NULL, NULL);

ZTEST(can_bytes, test_put_writes_most_significant_byte_first)
{
    uint8_t buf[4];

    can_put_be32(buf, 0x12345678);

    static const uint8_t expected[4] = {0x12, 0x34, 0x56, 0x78};

    zassert_mem_equal(buf, expected, sizeof(expected));
}

ZTEST(can_bytes, test_negative_values_use_twos_complement)
{
    uint8_t buf[4];

    can_put_be32(buf, -1);

    static const uint8_t expected[4] = {0xFF, 0xFF, 0xFF, 0xFF};

    zassert_mem_equal(buf, expected, sizeof(expected));
    zassert_equal(can_get_be32(buf), -1);
}

ZTEST(can_bytes, test_round_trip)
{
    static const int32_t values[] = {
        0, 1, -1, INT32_MAX, INT32_MIN,
        404000000,   /* 40.4 N, in 1e-7 degrees */
        -1110000000, /* 111.0 W: west longitudes are negative */
        128000,      /* 1280 m altitude, in cm */
    };

    for (size_t i = 0; i < ARRAY_SIZE(values); i++) {
        uint8_t buf[4];

        can_put_be32(buf, values[i]);
        zassert_equal(can_get_be32(buf), values[i], "value %d", values[i]);
    }
}

/* Packing at an offset only touches its own 4 bytes, which matters when
 * several values share one payload. */
ZTEST(can_bytes, test_put_only_touches_four_bytes)
{
    uint8_t buf[8];

    memset(buf, 0xA5, sizeof(buf));
    can_put_be32(&buf[2], 0x01020304);

    static const uint8_t expected[8] = {0xA5, 0xA5, 0x01, 0x02, 0x03, 0x04, 0xA5, 0xA5};

    zassert_mem_equal(buf, expected, sizeof(expected));
}

/**
 * @file test_health.c
 * @brief Tests for the thread health table in common/health.c.
 *
 * health.c is included directly, not linked from the common library, so the
 * tests can see its internal table. That lets each test start with an empty
 * table and set check-in times directly to test exact boundaries and the
 * 32-bit uptime rollover.
 *
 * On native_sim, simulated time only moves forward while the CPU sleeps,
 * not while code runs, so the timing checks here are exact.
 */
#include <errno.h>
#include <string.h>
#include <zephyr/ztest.h>

#include "common/health.c"

/* Set a thread's last check-in time to exactly `ms_ago` milliseconds ago. */
static void set_last_checkin(int id, uint32_t ms_ago)
{
    atomic_set(&entries[id].last_checkin_ms, (atomic_val_t)(k_uptime_get_32() - ms_ago));
}

/* Runs before each test so every test starts with an empty table. */
static void reset_table(void *fixture)
{
    ARG_UNUSED(fixture);
    memset(entries, 0, sizeof(entries));
    entry_count = 0;
}

ZTEST_SUITE(health, NULL, NULL, reset_table, NULL, NULL);

/* ---------------- Registration ---------------- */

ZTEST(health, test_register_returns_ids_in_order)
{
    zassert_equal(health_register("a", 100), 0);
    zassert_equal(health_register("b", 100), 1);
    zassert_equal(health_register("c", 100), 2);
    zassert_equal(health_count(), 3);
}

ZTEST(health, test_register_stores_name_and_timeout)
{
    int id = health_register("can_rx", 500);

    zassert_str_equal(health_name(id), "can_rx");
    zassert_equal(health_timeout_ms(id), 500);
}

ZTEST(health, test_register_rejects_zero_timeout)
{
    zassert_equal(health_register("bad", 0), -EINVAL);
    zassert_equal(health_count(), 0, "a rejected thread must not take a slot");
}

ZTEST(health, test_register_rejects_a_full_table)
{
    for (int i = 0; i < HEALTH_MAX_ENTRIES; i++) {
        zassert_equal(health_register("t", 100), i, "slot %d", i);
    }

    zassert_equal(health_register("one too many", 100), -ENOMEM);
    zassert_equal(health_count(), HEALTH_MAX_ENTRIES);
}

/* ---------------- Invalid ids ---------------- */

ZTEST(health, test_invalid_ids_are_handled_safely)
{
    int id = health_register("real", 100);

    set_last_checkin(id, 500); /* make the real thread late */

    const int bad_ids[] = {-1, 1, HEALTH_MAX_ENTRIES, 1000};

    for (size_t i = 0; i < ARRAY_SIZE(bad_ids); i++) {
        int bad = bad_ids[i];

        zassert_str_equal(health_name(bad), "?", "id %d", bad);
        zassert_equal(health_timeout_ms(bad), 0, "id %d", bad);
        zassert_equal(health_ms_since_checkin(bad), 0, "id %d", bad);
        zassert_false(health_is_late(bad), "id %d", bad);
        health_checkin(bad); /* must not crash or touch a real thread */
    }

    zassert_true(health_is_late(id), "checking in with bad ids changed a real thread");
}

/* ---------------- Lateness ---------------- */

ZTEST(health, test_new_thread_is_not_late)
{
    int id = health_register("t", 50);

    zassert_equal(health_ms_since_checkin(id), 0);
    zassert_false(health_is_late(id), "a thread must not be late before its first loop");
}

ZTEST(health, test_late_after_timeout_and_recovers_on_checkin)
{
    int id = health_register("t", 50);

    k_sleep(K_MSEC(30));
    zassert_false(health_is_late(id), "late after 30 ms with a 50 ms limit");

    k_sleep(K_MSEC(30));
    zassert_true(health_is_late(id), "not late after 60 ms with a 50 ms limit");

    health_checkin(id);
    zassert_false(health_is_late(id), "check-in should clear lateness");
    zassert_equal(health_ms_since_checkin(id), 0);
}

/* Exactly at the timeout is still on time; one millisecond past is late. */
ZTEST(health, test_late_only_after_the_timeout_has_passed)
{
    int id = health_register("t", 50);

    set_last_checkin(id, 50);
    zassert_false(health_is_late(id), "exactly 50 ms with a 50 ms limit should be on time");

    set_last_checkin(id, 51);
    zassert_true(health_is_late(id), "51 ms with a 50 ms limit should be late");
}

ZTEST(health, test_checkin_only_affects_its_own_thread)
{
    int a = health_register("a", 50);
    int b = health_register("b", 50);

    k_sleep(K_MSEC(60));
    health_checkin(a);

    zassert_false(health_is_late(a), "a checked in");
    zassert_true(health_is_late(b), "b did not check in");
}

/* k_uptime_get_32() wraps back to 0 after about 49.7 days. A check-in made
 * just before the wrap must still give the right elapsed time after it. */
ZTEST(health, test_elapsed_time_survives_uptime_rollover)
{
    int id = health_register("t", 50);
    uint32_t now = k_uptime_get_32();

    /* 21 ms before uptime 0, i.e. just before the counter wrapped. */
    atomic_set(&entries[id].last_checkin_ms, (atomic_val_t)(UINT32_MAX - 20U));

    zassert_equal(health_ms_since_checkin(id), now + 21U,
                  "elapsed time across the rollover should be now + 21 ms");
}

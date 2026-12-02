#include "unity.h"

#include <stdint.h>

#include "ble/ble_window.h"
#include "hal_ble.h"

void setUp(void)
{
}

void tearDown(void)
{
}

void test_init_arms_window(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 1000u);
    TEST_ASSERT_EQUAL_UINT32(1000u + HAL_BLE_CONNECT_WINDOW_MS, w.deadlineMs);
    TEST_ASSERT_TRUE(bleWindowAdvertising(&w));
    TEST_ASSERT_FALSE(bleWindowConnected(&w));
}

void test_poll_before_expiry_keeps_advertising(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 1000u);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE, bleWindowPoll(&w, 1000u + 1u));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE,
                          bleWindowPoll(&w, 1000u + HAL_BLE_CONNECT_WINDOW_MS - 1u));
    TEST_ASSERT_TRUE(bleWindowAdvertising(&w));
}

void test_poll_at_expiry_stops_advertising(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 1000u);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_STOP_ADV,
                          bleWindowPoll(&w, 1000u + HAL_BLE_CONNECT_WINDOW_MS));
    TEST_ASSERT_FALSE(bleWindowAdvertising(&w));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE,
                          bleWindowPoll(&w, 1000u + HAL_BLE_CONNECT_WINDOW_MS + 5000u));
}

void test_poll_after_expiry_stops_advertising(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 0u);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_STOP_ADV,
                          bleWindowPoll(&w, HAL_BLE_CONNECT_WINDOW_MS + 1u));
    TEST_ASSERT_FALSE(bleWindowAdvertising(&w));
}

void test_connected_session_never_times_out(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 0u);
    bleWindowOnConnect(&w, 100u);
    TEST_ASSERT_TRUE(bleWindowConnected(&w));
    TEST_ASSERT_FALSE(bleWindowAdvertising(&w));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE, bleWindowPoll(&w, 500000u));
    TEST_ASSERT_TRUE(bleWindowConnected(&w));
}

void test_disconnect_rearms_window(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 0u);
    bleWindowOnConnect(&w, 100u);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_START_ADV, bleWindowOnDisconnect(&w, 200u));
    TEST_ASSERT_FALSE(bleWindowConnected(&w));
    TEST_ASSERT_TRUE(bleWindowAdvertising(&w));
    TEST_ASSERT_EQUAL_UINT32(200u + HAL_BLE_CONNECT_WINDOW_MS, w.deadlineMs);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE,
                          bleWindowPoll(&w, 200u + HAL_BLE_CONNECT_WINDOW_MS - 1u));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_STOP_ADV,
                          bleWindowPoll(&w, 200u + HAL_BLE_CONNECT_WINDOW_MS));
}

void test_disconnect_after_expiry_while_connected_rearms(void)
{
    bleWindow_t w;

    bleWindowInit(&w, 0u);
    bleWindowOnConnect(&w, 50u);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE, bleWindowPoll(&w, 400000u));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_START_ADV,
                          bleWindowOnDisconnect(&w, 600000u));
    TEST_ASSERT_TRUE(bleWindowAdvertising(&w));
    TEST_ASSERT_FALSE(bleWindowConnected(&w));
    TEST_ASSERT_EQUAL_UINT32(600000u + HAL_BLE_CONNECT_WINDOW_MS, w.deadlineMs);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE,
                          bleWindowPoll(&w, 600000u + HAL_BLE_CONNECT_WINDOW_MS - 1u));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_STOP_ADV,
                          bleWindowPoll(&w, 600000u + HAL_BLE_CONNECT_WINDOW_MS));
}

void test_deadline_wraps_near_uint32_max(void)
{
    bleWindow_t w;
    uint32_t now = UINT32_MAX - 255u;
    uint32_t deadline = now + HAL_BLE_CONNECT_WINDOW_MS;

    bleWindowInit(&w, now);
    TEST_ASSERT_EQUAL_UINT32(deadline, w.deadlineMs);
    TEST_ASSERT_TRUE(deadline < now);
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_NONE, bleWindowPoll(&w, deadline - 1u));
    TEST_ASSERT_TRUE(bleWindowAdvertising(&w));
    TEST_ASSERT_EQUAL_INT(BLE_WINDOW_STOP_ADV, bleWindowPoll(&w, deadline));
    TEST_ASSERT_FALSE(bleWindowAdvertising(&w));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_arms_window);
    RUN_TEST(test_poll_before_expiry_keeps_advertising);
    RUN_TEST(test_poll_at_expiry_stops_advertising);
    RUN_TEST(test_poll_after_expiry_stops_advertising);
    RUN_TEST(test_connected_session_never_times_out);
    RUN_TEST(test_disconnect_rearms_window);
    RUN_TEST(test_disconnect_after_expiry_while_connected_rearms);
    RUN_TEST(test_deadline_wraps_near_uint32_max);
    return UNITY_END();
}

/*
 * LP TX ring producer tests.  The ring header is platform-neutral so the
 * single-producer/single-consumer contract can be checked on the host without
 * the RISC-V LP toolchain.
 */
#include "unity.h"

#include "lp_core/lp_uart_ring.h"

#include <string.h>

static volatile uint8_t s_buf[LP_UART_TX_RING_SIZE];
static volatile uint32_t s_head;
static volatile uint32_t s_tail;

void setUp(void)
{
    memset((void *)s_buf, 0, sizeof(s_buf));
    s_head = 0u;
    s_tail = 0u;
}

void tearDown(void)
{
}

static void test_empty_ring_reports_free_capacity(void)
{
    TEST_ASSERT_EQUAL_UINT32(LP_UART_TX_RING_SIZE,
                             lpUartRingFree(s_head, s_tail,
                                            LP_UART_TX_RING_SIZE));
    TEST_ASSERT_EQUAL_UINT32(0u, lpUartRingUsed(s_head, s_tail));
}

static void test_ring_used_zero_one_and_full(void)
{
    TEST_ASSERT_EQUAL_UINT32(0u, lpUartRingUsed(0u, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, lpUartRingUsed(1u, 0u));
    TEST_ASSERT_EQUAL_UINT32(LP_UART_RING_SIZE,
                             lpUartRingUsed(LP_UART_RING_SIZE, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, lpUartRingUsed(0u, 0xFFFFFFFFu));
}

static void test_partial_write_reports_accepted_count(void)
{
    uint8_t fill[LP_UART_TX_RING_SIZE - 2];
    const uint8_t more[10] = { 1u, 2u, 3u, 4u, 5u,
                               6u, 7u, 8u, 9u, 10u };

    memset(fill, 0x5A, sizeof(fill));
    TEST_ASSERT_EQUAL_UINT32(
        (uint32_t)sizeof(fill),
        lpUartTxEnqueue(s_buf, LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                        &s_head, s_tail, fill, sizeof(fill)));
    TEST_ASSERT_EQUAL_UINT32(2u, lpUartRingFree(s_head, s_tail,
                                                LP_UART_TX_RING_SIZE));

    TEST_ASSERT_EQUAL_UINT32(2u,
        lpUartTxEnqueue(s_buf, LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                        &s_head, s_tail, more, sizeof(more)));
    TEST_ASSERT_EQUAL_UINT32(LP_UART_TX_RING_SIZE,
                             lpUartRingUsed(s_head, s_tail));
}

static void test_full_ring_accepts_nothing(void)
{
    uint8_t data[LP_UART_TX_RING_SIZE];

    memset(data, 0xA5, sizeof(data));
    TEST_ASSERT_EQUAL_UINT32(
        LP_UART_TX_RING_SIZE,
        lpUartTxEnqueue(s_buf, LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                        &s_head, s_tail, data, sizeof(data)));
    TEST_ASSERT_EQUAL_UINT32(0u,
        lpUartTxEnqueue(s_buf, LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                        &s_head, s_tail, data, 1u));
    TEST_ASSERT_EQUAL_UINT32(0u,
        lpUartRingFree(s_head, s_tail, LP_UART_TX_RING_SIZE));
}

static void test_wrap_around_preserves_payload_order(void)
{
    uint8_t first[100];
    uint8_t second[120];
    uint8_t expected[220];
    uint32_t accepted;

    for (uint32_t i = 0; i < sizeof(first); ++i) {
        first[i] = (uint8_t)i;
        expected[i] = first[i];
    }
    for (uint32_t i = 0; i < sizeof(second); ++i) {
        second[i] = (uint8_t)(0x80u + i);
        expected[sizeof(first) + i] = second[i];
    }

    TEST_ASSERT_EQUAL_UINT32(100u,
        lpUartTxEnqueue(s_buf, LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                        &s_head, s_tail, first, sizeof(first)));

    s_tail += 90u;
    accepted = lpUartTxEnqueue(s_buf, LP_UART_TX_RING_MASK,
                               LP_UART_TX_RING_SIZE, &s_head, s_tail, second,
                               sizeof(second));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)sizeof(second), accepted);

    for (uint32_t i = 0; i < 10u + accepted; ++i) {
        TEST_ASSERT_EQUAL_HEX8(expected[90u + i],
                               s_buf[(90u + i) & LP_UART_TX_RING_MASK]);
    }
}

static void test_contiguous_chunk_stops_at_buffer_end(void)
{
    TEST_ASSERT_EQUAL_UINT32(50u,
        lpUartRingContiguous(LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE, 100u,
                             50u));
    TEST_ASSERT_EQUAL_UINT32(50u,
        lpUartRingContiguous(LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE, 0u,
                             50u));
    TEST_ASSERT_EQUAL_UINT32(8u,
        lpUartRingContiguous(LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE, 120u,
                             8u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_empty_ring_reports_free_capacity);
    RUN_TEST(test_ring_used_zero_one_and_full);
    RUN_TEST(test_partial_write_reports_accepted_count);
    RUN_TEST(test_full_ring_accepts_nothing);
    RUN_TEST(test_wrap_around_preserves_payload_order);
    RUN_TEST(test_contiguous_chunk_stops_at_buffer_end);
    return UNITY_END();
}

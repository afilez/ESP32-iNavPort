#include <stdint.h>
#include <stdio.h>

#include "esp_cpu.h"
#include "fixed.h"
#include "fc_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static volatile uint32_t s_sink;

static uint32_t cycles_baseline(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    uint32_t acc = 0;
    for (int i = 0; i < n; i++) {
        acc += (uint32_t)i;
    }
    s_sink = acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    q15_t acc = 0;
    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = q15Mul(a, (q15_t)-1234);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_mac(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    q15_t acc = 0;
    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = q15Mac(acc, a, (q15_t)1234);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q30_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t a = INT32_MIN + 17;
    q30_t acc = 0;
    for (int i = 0; i < n; i++) {
        a += 7919;
        acc = q30Mul(a, 123456789);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q16_mul(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t a = INT32_MIN + 17;
    q16_t acc = 0;
    for (int i = 0; i < n; i++) {
        a += 7919;
        acc = q16Mul(a, 123456);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_div(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    q15_t acc = 0;
    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = q15Div(a, (q15_t)1234);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q16_div(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t a = INT32_MIN + 17;
    q16_t acc = 0;
    for (int i = 0; i < n; i++) {
        a += 7919;
        acc = q16Div(a, 123456);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q15_sqrt(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    q15_t acc = 0;
    for (int i = 0; i < n; i++) {
        acc = q15Sqrt((q15_t)(1 + (i & 0x7FFE)));
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_q30_sqrt(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t acc = 0;
    uint64_t sq = (uint64_t)1 << 58;
    for (int i = 0; i < n; i++) {
        sq += (uint64_t)0x1F3A5C7E9ULL;
        if (sq >= ((uint64_t)1 << 62)) {
            sq = ((uint64_t)1 << 58) + 12345;
        }
        acc = q30SqrtFromSq(sq);
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_atan2(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int16_t a = INT16_MIN + 17;
    int32_t acc = 0;
    for (int i = 0; i < n; i++) {
        a = (int16_t)(a + 37);
        acc = radAtan2(a, (q15_t)(a >> 1));
    }
    s_sink = (uint32_t)acc;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_sincos(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    int32_t ang = -RAD_PI;
    q15_t s = 0;
    q15_t c = 0;
    for (int i = 0; i < n; i++) {
        ang += 137;
        if (ang >= RAD_PI) {
            ang = -RAD_PI;
        }
        radSinCos(ang, &s, &c);
    }
    s_sink = (uint32_t)s + (uint32_t)c;
    return esp_cpu_get_cycle_count() - c0;
}

static uint32_t cycles_normalize(int n)
{
    uint32_t c0 = esp_cpu_get_cycle_count();
    q30_t w = 900000000, x = -400000000, y = 200000000, z = 100000000;
    for (int i = 0; i < n; i++) {
        w += 1000;
        if (w > Q30_ONE) {
            w = 900000000;
        }
        q30Normalize(&w, &x, &y, &z);
    }
    s_sink = (uint32_t)w;
    return esp_cpu_get_cycle_count() - c0;
}

static void report(const char *name, uint32_t total, uint32_t base, int n, int target)
{
    int32_t per = (int32_t)((total - base) / (uint32_t)n);
    printf("%-18s %6ld cycles  target <=%4d  %s\n", name, (long)per, target,
           (target == 0 || per <= target) ? "ok" : "OVER");
    vTaskDelay(pdMS_TO_TICKS(400));
}

void app_main(void)
{
    int n_fast = 200000;
    int n_slow = 20000;
    uint32_t b_fast = cycles_baseline(n_fast);
    uint32_t b_slow = cycles_baseline(n_slow);

    FC_LOG_ERROR("[fc_log] demo line\n");
    printf("\nF1 cycle benchmark (ESP32-C6, %d MHz)\n", 160);
    for (int round = 0; round < 100; round++) {
    FC_LOG_ERROR("[fc_log] demo line %d\n", round);
    printf("--- round %d ---\n", round);
    report("q15Mul", cycles_q15_mul(n_fast), b_fast, n_fast, 3);
    report("q15Mac", cycles_q15_mac(n_fast), b_fast, n_fast, 4);
    report("q30Mul", cycles_q30_mul(n_fast), b_fast, n_fast, 8);
    report("q16Mul", cycles_q16_mul(n_fast), b_fast, n_fast, 8);
    report("q15Div", cycles_q15_div(n_fast), b_fast, n_fast, 60);
    report("q16Div", cycles_q16_div(n_fast), b_fast, n_fast, 60);
    report("q15Sqrt", cycles_q15_sqrt(n_slow), b_slow, n_slow, 120);
    report("q30SqrtFromSq", cycles_q30_sqrt(n_slow), b_slow, n_slow, 200);
    report("radAtan2", cycles_atan2(n_slow), b_slow, n_slow, 120);
    report("radSinCos", cycles_sincos(n_slow), b_slow, n_slow, 160);
    report("q30Normalize", cycles_normalize(n_slow), b_slow, n_slow, 300);
    printf("bench done\n");
    vTaskDelay(1500 / portTICK_PERIOD_MS);
    }
}

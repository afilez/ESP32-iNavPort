#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum { UART_NUM_0 = 0, UART_NUM_1 = 1, UART_NUM_MAX } uart_num_t;

typedef struct { uint32_t baud_rate; uint32_t data_bits; uint32_t parity;
                 uint32_t stop_bits; uint32_t flow_ctrl; uint32_t pin_tx;
                 uint32_t pin_rx; uint32_t pin_rts; uint32_t pin_cts; } uart_config_t;

bool halUartCreate(uart_num_t num, const uart_config_t *cfg) { (void)num; (void)cfg; return false; }
int  halUartWrite(uart_num_t num, const uint8_t *data, size_t len) { (void)num; (void)data; (void)len; return 0; }
int  halUartRead(uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) { (void)num; (void)buf; (void)bufLen; (void)timeoutMs; return 0; }
void halUartDeinit(uart_num_t num) { (void)num; }

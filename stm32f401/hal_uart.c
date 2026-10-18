#include "../hw/hal_uart.h"

bool halUartCreate(uart_num_t num, const uart_config_t *cfg) { (void)num; (void)cfg; return false; }
int  halUartWrite(uart_num_t num, const uint8_t *data, size_t len) { (void)num; (void)data; (void)len; return 0; }
int  halUartRead(uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) { (void)num; (void)buf; (void)bufLen; (void)timeoutMs; return 0; }
void halUartDeinit(uart_num_t num) { (void)num; }

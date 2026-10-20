/* bare-metal syscall stubs for STM32F401 (Newlib reent) */

#include <sys/stat.h>

extern char __end__[];
static char *s_heap = NULL;

/* UART2 bases for stdout (same pins as CRSF/IBUS telemetry) */
#define UART2_BASE  0x40004400UL
#define UART2_SR    (*(volatile uint32_t *)(UART2_BASE + 0x00))
#define UART2_DR    (*(volatile uint32_t *)(UART2_BASE + 0x04))
#define UART2_SR_TXE (1U << 7)
#define UART2_SR_TC  (1U << 6)

caddr_t _sbrk (int incr)
{
    if (s_heap == NULL)
        s_heap = __end__;
    char *prev = s_heap;
    s_heap += incr;
    return (caddr_t) prev;
}

int _write (int fd, const char *buf, int len) {
    int i = 0;

    /* Only stdout/stderr supported */
    if (fd != 1 && fd != 2) return -1;

    for (i = 0; i < len; i++) {
        /* Wait for transmit data register empty */
        while (!(UART2_SR & UART2_SR_TXE));
        UART2_DR = (uint8_t)buf[i];
    }
    /* Wait for transmission complete */
    while (!(UART2_SR & UART2_SR_TC));
    return len;
}

int _read  (int fd, char *buf, int len)     { (void)fd; (void)buf; (void)len; return -1; }
int _close (int fd)                          { (void)fd; return 0; }
int _lseek (int fd, int p, int d)            { (void)fd; (void)p; (void)d; return 0; }
int _fstat (int fd, struct stat *st)         { (void)fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd)                          { (void)fd; return 1; }
int _kill  (int p, int s)                    { (void)p; (void)s; return -1; }
int _getpid(void)                            { return 1; }

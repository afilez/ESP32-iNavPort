/*
 * STM32F401 I2C HAL - bare-metal, no CMSIS/HAL dependencies.
 *
 * I2C1 on PB6 (SCL) / PB7 (SDA), alternate function 4. The controller runs in
 * 7-bit master mode at 100 kHz or 400 kHz; APB1 is 42 MHz, matching hal_uart.c.
 */
#include "../hw/hal_i2c.h"

#include <stddef.h>

#define I2C1_BASE     0x40005400UL
#define GPIOB_BASE    0x40020400UL
#define RCC_BASE      0x40023800UL

#define I2C_CR1       0x00U
#define I2C_CR2       0x04U
#define I2C_DR        0x10U
#define I2C_SR1       0x14U
#define I2C_SR2       0x18U
#define I2C_CCR       0x1CU
#define I2C_TRISE     0x20U

#define CR1_PE        (1U << 0)
#define CR1_START     (1U << 8)
#define CR1_STOP      (1U << 9)
#define CR1_ACK       (1U << 10)
#define CR1_SWRST     (1U << 15)

#define SR1_SB        (1U << 0)
#define SR1_ADDR      (1U << 1)
#define SR1_BTF       (1U << 2)
#define SR1_RXNE      (1U << 6)
#define SR1_TXE       (1U << 7)
#define SR1_AF        (1U << 10)

#define SR2_MSL       (1U << 0)
#define SR2_BUSY      (1U << 1)

#define RCC_AHB1ENR   0x30U
#define RCC_APB1ENR   0x40U
#define GPIOBEN       (1U << 1)
#define I2C1EN        (1U << 21)

#define GPIO_MODER    0x00U
#define GPIO_OTYPER   0x04U
#define GPIO_OSPEEDR  0x08U
#define GPIO_PUPDR    0x0CU
#define GPIO_AFRL     0x20U

#define I2C_APB1_HZ   42000000UL
#define I2C_TIMEOUT   200000U
#define I2C_SCL_PIN   6U
#define I2C_SDA_PIN   7U

static volatile uint32_t *const s_rccAhb1 = (volatile uint32_t *)(RCC_BASE + RCC_AHB1ENR);
static volatile uint32_t *const s_rccApb1 = (volatile uint32_t *)(RCC_BASE + RCC_APB1ENR);
static volatile uint32_t *const s_gpio = (volatile uint32_t *)(GPIOB_BASE);
static volatile uint32_t *const s_i2c = (volatile uint32_t *)(I2C1_BASE);

static uint32_t s_hz;
static bool s_ready;

static bool speedSupported(uint32_t hz)
{
    return hz == 100000U || hz == 400000U;
}

static void programSpeed(uint32_t hz)
{
    uint32_t ccr = (hz == 400000U) ? (I2C_APB1_HZ / (2U * 400000U))
                                   : (I2C_APB1_HZ / (2U * 100000U));

    s_i2c[I2C_CCR] = ccr;
    s_i2c[I2C_TRISE] = (I2C_APB1_HZ / 1000000U) + 1U;
    s_hz = hz;
}

static bool waitSr1(uint32_t mask)
{
    for (uint32_t i = 0U; i < I2C_TIMEOUT; ++i) {
        if ((s_i2c[I2C_SR1] & mask) != 0U) {
            return true;
        }
        if ((s_i2c[I2C_SR1] & SR1_AF) != 0U) {
            return false;
        }
    }
    return false;
}

static void clearAddr(void)
{
    (void)s_i2c[I2C_SR1];
    (void)s_i2c[I2C_SR2];
}

static bool startAddress(uint8_t addr7, bool read)
{
    for (uint32_t i = 0U; i < I2C_TIMEOUT; ++i) {
        if ((s_i2c[I2C_SR2] & SR2_BUSY) == 0U) {
            break;
        }
    }

    s_i2c[I2C_CR1] |= CR1_START;
    if (!waitSr1(SR1_SB)) {
        return false;
    }
    s_i2c[I2C_DR] = (uint32_t)((addr7 << 1) | (read ? 1U : 0U));
    if (!waitSr1(SR1_ADDR)) {
        return false;
    }
    clearAddr();
    return true;
}

static void stopBus(void)
{
    s_i2c[I2C_CR1] |= CR1_STOP;
}

bool halI2cInit(const hal_i2c_config_t *cfg)
{
    if (cfg == NULL || s_ready || !speedSupported(cfg->hz) ||
        cfg->sda != I2C_SDA_PIN || cfg->scl != I2C_SCL_PIN) {
        return false;
    }

    *s_rccAhb1 |= GPIOBEN;
    *s_rccApb1 |= I2C1EN;

    s_gpio[GPIO_MODER] &= ~((3U << (I2C_SCL_PIN * 2U)) | (3U << (I2C_SDA_PIN * 2U)));
    s_gpio[GPIO_MODER] |= (2U << (I2C_SCL_PIN * 2U)) | (2U << (I2C_SDA_PIN * 2U));
    s_gpio[GPIO_OTYPER] |= (1U << I2C_SCL_PIN) | (1U << I2C_SDA_PIN);
    s_gpio[GPIO_OSPEEDR] |= (3U << (I2C_SCL_PIN * 2U)) | (3U << (I2C_SDA_PIN * 2U));
    s_gpio[GPIO_PUPDR] &= ~((3U << (I2C_SCL_PIN * 2U)) | (3U << (I2C_SDA_PIN * 2U)));
    s_gpio[GPIO_PUPDR] |= (1U << (I2C_SCL_PIN * 2U)) | (1U << (I2C_SDA_PIN * 2U));
    s_gpio[GPIO_AFRL] &= ~((0xFU << (I2C_SCL_PIN * 4U)) | (0xFU << (I2C_SDA_PIN * 4U)));
    s_gpio[GPIO_AFRL] |= (4U << (I2C_SCL_PIN * 4U)) | (4U << (I2C_SDA_PIN * 4U));

    s_i2c[I2C_CR1] |= CR1_SWRST;
    s_i2c[I2C_CR1] &= ~CR1_SWRST;
    s_i2c[I2C_CR2] = I2C_APB1_HZ / 1000000U;
    programSpeed(cfg->hz);
    s_i2c[I2C_CR1] |= CR1_PE;
    s_i2c[I2C_CR1] |= CR1_ACK;

    s_ready = true;
    return true;
}

bool halI2cSetSpeed(uint32_t hz)
{
    if (!s_ready || !speedSupported(hz)) {
        return false;
    }
    if (hz != s_hz) {
        programSpeed(hz);
    }
    return true;
}

bool halI2cProbe(uint8_t addr7)
{
    if (!s_ready || addr7 > 0x7FU) {
        return false;
    }
    if (!startAddress(addr7, false)) {
        stopBus();
        return false;
    }
    stopBus();
    return true;
}

bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len)
{
    if (!s_ready || addr7 > 0x7FU || data == NULL || len == 0U) {
        return false;
    }
    if (!startAddress(addr7, false)) {
        stopBus();
        return false;
    }
    for (size_t i = 0U; i < len; ++i) {
        if (!waitSr1(SR1_TXE)) {
            stopBus();
            return false;
        }
        s_i2c[I2C_DR] = data[i];
    }
    if (!waitSr1(SR1_BTF)) {
        stopBus();
        return false;
    }
    stopBus();
    return true;
}

bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    if (!s_ready || addr7 > 0x7FU || data == NULL || len == 0U) {
        return false;
    }
    if (!startAddress(addr7, false)) {
        stopBus();
        return false;
    }
    if (!waitSr1(SR1_TXE)) {
        stopBus();
        return false;
    }
    s_i2c[I2C_DR] = reg;
    if (!waitSr1(SR1_BTF)) {
        stopBus();
        return false;
    }

    s_i2c[I2C_CR1] |= CR1_START;
    if (!waitSr1(SR1_SB)) {
        stopBus();
        return false;
    }
    s_i2c[I2C_DR] = (uint32_t)((addr7 << 1) | 1U);
    if (!waitSr1(SR1_ADDR)) {
        stopBus();
        return false;
    }
    clearAddr();

    for (size_t i = 0U; i < len; ++i) {
        if (i + 1U == len) {
            s_i2c[I2C_CR1] &= ~CR1_ACK;
        }
        if (!waitSr1(SR1_RXNE)) {
            stopBus();
            return false;
        }
        data[i] = (uint8_t)s_i2c[I2C_DR];
    }
    stopBus();
    s_i2c[I2C_CR1] |= CR1_ACK;
    return true;
}

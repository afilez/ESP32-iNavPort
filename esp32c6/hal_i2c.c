#include "hal_i2c.h"

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define I2C_TIMEOUT_MS    2
#define I2C_LOCK_WAIT_MS 10

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev[128];
static uint32_t s_hz;
static bool s_ready;
static SemaphoreHandle_t s_lock;

/*
 * The mutex protects s_dev[] and s_hz only. It is never held across an I2C
 * transfer: the ESP-IDF driver already serialises transactions on the bus.
 */
static bool stateLock(void)
{
    return s_lock != NULL &&
           xSemaphoreTake(s_lock, pdMS_TO_TICKS(I2C_LOCK_WAIT_MS)) == pdTRUE;
}

static void stateUnlock(void)
{
    (void)xSemaphoreGive(s_lock);
}

static void recoverFromTimeout(esp_err_t err)
{
    if (err == ESP_ERR_TIMEOUT && s_bus != NULL) {
        /* One reset per timed-out transaction; no retry here. */
        (void)i2c_master_bus_reset(s_bus);
    }
}

static void discardDevice(i2c_master_dev_handle_t dev)
{
    esp_err_t err = i2c_master_bus_rm_device(dev);

    if (err != ESP_OK) {
        /* s_dev[] never referenced this duplicate; a refused removal has no
         * safe recovery path and must not replace the winning handle. */
    }
}

static i2c_master_dev_handle_t getDevice(uint8_t addr)
{
    i2c_master_dev_handle_t dev;
    i2c_master_dev_handle_t created = NULL;
    uint32_t hz;

    if (!stateLock()) {
        return NULL;
    }
    dev = s_dev[addr];
    hz = s_hz;
    stateUnlock();
    if (dev != NULL) {
        return dev;
    }

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = hz,
    };
    if (i2c_master_bus_add_device(s_bus, &cfg, &created) != ESP_OK) {
        return NULL;
    }

    if (!stateLock()) {
        discardDevice(created);
        return NULL;
    }
    if (s_dev[addr] != NULL) {
        /* Another caller installed the handle while this one was creating. */
        dev = s_dev[addr];
        stateUnlock();
        discardDevice(created);
        return dev;
    }
    if (s_hz != hz) {
        /* halI2cSetSpeed() changed the clock while this handle was created. */
        stateUnlock();
        discardDevice(created);
        return NULL;
    }
    s_dev[addr] = created;
    stateUnlock();
    return created;
}

bool halI2cInit(const hal_i2c_config_t *cfg)
{
    if (cfg == NULL || s_ready || cfg->hz != 400000) {
        return false;
    }
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return false;
        }
    }
    i2c_master_bus_config_t bus = {
        .i2c_port = (i2c_port_num_t)cfg->port,
        .sda_io_num = cfg->sda,
        .scl_io_num = cfg->scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus, &s_bus) != ESP_OK) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return false;
    }
    s_hz = cfg->hz;
    s_ready = true;
    return true;
}

bool halI2cSetSpeed(uint32_t hz)
{
    if (!s_ready || hz == 0U) {
        return false;
    }
    if (!stateLock()) {
        return false;
    }
    if (hz == s_hz) {
        stateUnlock();
        return true;
    }

    for (uint8_t addr = 0U; addr < 128U; ++addr) {
        if (s_dev[addr] != NULL) {
            esp_err_t err = i2c_master_bus_rm_device(s_dev[addr]);

            if (err != ESP_OK) {
                /* Keep the failed handle and every later handle; the clock
                 * stays unchanged so the retained handles remain valid. */
                stateUnlock();
                return false;
            }
            s_dev[addr] = NULL;
        }
    }
    s_hz = hz;
    stateUnlock();
    return true;
}

bool halI2cProbe(uint8_t addr7)
{
    esp_err_t err;

    if (!s_ready || addr7 > 0x7F) {
        return false;
    }
    err = i2c_master_probe(s_bus, addr7, I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        return true;
    }
    recoverFromTimeout(err);
    return false;
}

bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len)
{
    i2c_master_dev_handle_t dev;
    esp_err_t err;

    if (!s_ready || addr7 > 0x7F || data == NULL) {
        return false;
    }
    dev = getDevice(addr7);
    if (dev == NULL) {
        return false;
    }
    err = i2c_master_transmit(dev, data, len, I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        return true;
    }
    recoverFromTimeout(err);
    return false;
}

bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    i2c_master_dev_handle_t dev;
    esp_err_t err;

    if (!s_ready || addr7 > 0x7F || data == NULL) {
        return false;
    }
    dev = getDevice(addr7);
    if (dev == NULL) {
        return false;
    }
    err = i2c_master_transmit_receive(dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        return true;
    }
    recoverFromTimeout(err);
    return false;
}

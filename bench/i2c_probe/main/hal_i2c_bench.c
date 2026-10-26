#include "hal_i2c_bench.h"

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "hal_i2c.h"

#define I2C_TIMEOUT_DEFAULT_MS 20

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev[128];
static uint32_t s_hz;
static uint32_t s_timeoutMs = I2C_TIMEOUT_DEFAULT_MS;
static bool s_ready;

void halI2cSetTimeoutExt(uint32_t ms)
{
    s_timeoutMs = ms ? ms : 1;
}

static void clearDevices(void)
{
    for (size_t i = 0; i < sizeof(s_dev) / sizeof(s_dev[0]); i++) {
        s_dev[i] = NULL;
    }
}

static i2c_master_dev_handle_t getDevice(uint8_t addr)
{
    if (s_dev[addr] != NULL) {
        return s_dev[addr];
    }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = s_hz,
    };
    if (i2c_master_bus_add_device(s_bus, &cfg, &s_dev[addr]) != ESP_OK) {
        s_dev[addr] = NULL;
        return NULL;
    }
    return s_dev[addr];
}

bool halI2cInit(const hal_i2c_config_t *cfg)
{
    if (cfg == NULL || s_ready || cfg->hz == 0) {
        return false;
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
        s_bus = NULL;
        return false;
    }
    clearDevices();
    s_hz = cfg->hz;
    s_ready = true;
    return true;
}

bool halI2cDeinitExt(void)
{
    if (!s_ready) {
        return false;
    }
    bool ok = true;
    for (size_t i = 0; i < sizeof(s_dev) / sizeof(s_dev[0]); i++) {
        if (s_dev[i] != NULL) {
            if (i2c_master_bus_rm_device(s_dev[i]) != ESP_OK) {
                ok = false;
            }
        }
    }
    clearDevices();
    if (i2c_del_master_bus(s_bus) != ESP_OK) {
        ok = false;
    }
    s_bus = NULL;
    s_ready = false;
    return ok;
}

bool halI2cProbe(uint8_t addr7)
{
    if (!s_ready || addr7 > 0x7F) {
        return false;
    }
    return i2c_master_probe(s_bus, addr7, s_timeoutMs) == ESP_OK;
}

bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len)
{
    if (!s_ready || addr7 > 0x7F || data == NULL) {
        return false;
    }
    i2c_master_dev_handle_t dev = getDevice(addr7);
    if (dev == NULL) {
        return false;
    }
    return i2c_master_transmit(dev, data, len, s_timeoutMs) == ESP_OK;
}

bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    if (!s_ready || addr7 > 0x7F || data == NULL) {
        return false;
    }
    i2c_master_dev_handle_t dev = getDevice(addr7);
    if (dev == NULL) {
        return false;
    }
    return i2c_master_transmit_receive(dev, &reg, 1, data, len, s_timeoutMs) == ESP_OK;
}

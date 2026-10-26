#include <stdio.h>

#include "bmp180.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal_i2c.h"
#include "hal_i2c_bench.h"
#include "mag.h"
#include "mpu6050.h"
#include "platform.h"

uint32_t platformMillis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void platformDelayMs(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static int s_found;
static uint8_t s_foundAddr[16];

static void scan(uint8_t sda, uint8_t scl)
{
    hal_i2c_config_t cfg = { .port = 0, .sda = sda, .scl = scl, .hz = 400000 };
    if (!halI2cInit(&cfg)) {
        printf("i2c init failed on %u/%u\n", sda, scl);
        return;
    }
    printf("i2c scan sda=%u scl=%u\n", sda, scl);
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (halI2cProbe(addr)) {
            printf("  found 0x%02X\n", addr);
            if (s_found < (int)(sizeof(s_foundAddr) / sizeof(s_foundAddr[0]))) {
                s_foundAddr[s_found] = addr;
            }
            s_found++;
        }
    }
}

static const uint8_t s_headerPins[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 14, 15, 18, 19, 20 };

static const struct {
    uint8_t addr;
    const char *name;
} s_deviceAddrs[] = {
    { 0x68, "mpu6050" },
    { 0x77, "bmp180" },
    { 0x0D, "mag_ak8963" },
    { 0x1E, "mag_hmc5883l" },
};

static int s_pairsScanned;
static int s_pairsAcked;

static void scanAllPairs(void)
{
    const size_t pinCount = sizeof(s_headerPins) / sizeof(s_headerPins[0]);
    const size_t devCount = sizeof(s_deviceAddrs) / sizeof(s_deviceAddrs[0]);

    halI2cSetTimeoutExt(5);
    for (size_t sdaIdx = 0; sdaIdx < pinCount; sdaIdx++) {
        for (size_t sclIdx = 0; sclIdx < pinCount; sclIdx++) {
            uint8_t sda = s_headerPins[sdaIdx];
            uint8_t scl = s_headerPins[sclIdx];
            if (sda == scl) {
                continue;
            }
            hal_i2c_config_t cfg = { .port = 0, .sda = sda, .scl = scl, .hz = 100000 };
            if (!halI2cInit(&cfg)) {
                continue;
            }
            s_pairsScanned++;
            for (size_t dev = 0; dev < devCount; dev++) {
                if (halI2cProbe(s_deviceAddrs[dev].addr)) {
                    s_pairsAcked++;
                    printf("ACK sda=%u scl=%u addr=0x%02X %s\n",
                           sda, scl, s_deviceAddrs[dev].addr, s_deviceAddrs[dev].name);
                }
            }
            halI2cDeinitExt();
            vTaskDelay(1);
        }
    }
    halI2cSetTimeoutExt(20);
    printf("pairs_scanned=%d acked=%d\n", s_pairsScanned, s_pairsAcked);
}

static void detailedPass(int mpuOk, int bmpOk, int magOk)
{
    printf("status found=%d [", s_found);
    int shown = s_found < (int)(sizeof(s_foundAddr) / sizeof(s_foundAddr[0]))
                    ? s_found
                    : (int)(sizeof(s_foundAddr) / sizeof(s_foundAddr[0]));
    for (int i = 0; i < shown; i++) {
        printf("%s0x%02X", i ? " " : "", s_foundAddr[i]);
    }
    printf("] mpu=%d bmp=%d mag=%d type=%d\n",
           mpuOk, bmpOk, magOk, (int)magGetType());

    uint8_t raw[14];
    if (halI2cRead(0x68, 0x3B, raw, sizeof(raw))) {
        printf("raw3b=");
        for (size_t i = 0; i < sizeof(raw); i++) {
            printf("%s%02X", i ? " " : "", raw[i]);
        }
        printf("\n");
    } else {
        printf("raw3b=read failed\n");
    }

    static const struct {
        const char *name;
        uint8_t reg;
    } s_diagRegs[] = {
        { "whoami", 0x75 },
        { "pwr_mgmt_1", 0x6B },
        { "config", 0x1A },
        { "gyro_config", 0x1B },
        { "accel_config", 0x1C },
    };
    for (size_t i = 0; i < sizeof(s_diagRegs) / sizeof(s_diagRegs[0]); i++) {
        uint8_t val;
        if (halI2cRead(0x68, s_diagRegs[i].reg, &val, 1)) {
            printf("%s=0x%02X\n", s_diagRegs[i].name, val);
        } else {
            printf("%s=read failed\n", s_diagRegs[i].name);
        }
    }

    imuSample_t imu;
    magSample_t mag;
    if (mpu6050Read(&imu)) {
        printf("imu ax=%d ay=%d az=%d gx=%d gy=%d gz=%d t=%d\n",
               imu.ax, imu.ay, imu.az, imu.gx, imu.gy, imu.gz, imu.tempCentiC);
    }
    if (magRead(&mag)) {
        printf("mag mx=%d my=%d mz=%d\n", mag.mx, mag.my, mag.mz);
    }
}

void app_main(void)
{
    scan(20, 19);

    int mpuOk = (int)mpu6050Init();
    int bmpOk = (int)bmp180Init();
    int magOk = (int)magInit();
    printf("mpu6050Init=%d\n", mpuOk);
    printf("bmp180Init=%d\n", bmpOk);
    printf("magInit=%d type=%d\n", magOk, (int)magGetType());

    detailedPass(mpuOk, bmpOk, magOk);

    halI2cDeinitExt();
    scanAllPairs();

    hal_i2c_config_t cfg = { .port = 0, .sda = 20, .scl = 19, .hz = 400000 };
    if (!halI2cInit(&cfg)) {
        printf("i2c re-init failed on 20/19\n");
    }
    while (1) {
        detailedPass(mpuOk, bmpOk, magOk);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

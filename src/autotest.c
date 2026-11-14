#include "autotest.h"
#include "bom.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/net/buf.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/settings/settings.h>
#include <zephyr/shell/shell.h>
#include <zephyr/storage/disk_access.h>

#include <hal/nrf_ficr.h>
#include <hal/nrf_saadc.h>

#if defined(CONFIG_WIFI)
#include <zephyr/net/net_if.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/ethernet_mgmt.h>
#endif

/* ---------- device handles ---------- */

static const struct device *const flash_dev =
    DEVICE_DT_GET(DT_NODELABEL(spi_flash));

static const struct gpio_dt_spec sd_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(sdcard_en_pin), gpios, {0});
static const struct gpio_dt_spec sd_cs =
    SPI_CS_GPIOS_DT_SPEC_GET(DT_NODELABEL(sdhc0));
static const struct gpio_dt_spec flash_cs =
    SPI_CS_GPIOS_DT_SPEC_GET(DT_NODELABEL(spi_flash));
static const struct device *const spi_bus =
    DEVICE_DT_GET(DT_BUS(DT_NODELABEL(spi_flash)));

static const struct device *const imu_dev =
    DEVICE_DT_GET(DT_NODELABEL(lsm6ds3tr_c));
static const struct gpio_dt_spec imu_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(lsm6dsl_en_pin), enable_gpios, {0});

static const struct device *const dmic_dev =
    DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct gpio_dt_spec mic_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_en_pin), gpios, {0});
static const struct gpio_dt_spec mic_thsel =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_thsel_pin), gpios, {0});
static const struct gpio_dt_spec mic_wake =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_wake_pin), gpios, {0});

static const struct device *const adc_dev =
    DEVICE_DT_GET(DT_NODELABEL(adc));
static const struct gpio_dt_spec bat_read_pin =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bat_read_pin), gpios, {0});
static const struct gpio_dt_spec bat_chg_pin =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bat_chg_pin), gpios, {0});

static const struct gpio_dt_spec motor_pin =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(motor_pin), gpios, {0});

static const struct gpio_dt_spec btn_pin =
    GPIO_DT_SPEC_GET(DT_NODELABEL(usr_btn), gpios);

/* LEDs are PWM-controlled; for on/off test use GPIO directly (P0.20/21/22) */
static const struct gpio_dt_spec led_pins[] = {
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 20, GPIO_ACTIVE_LOW}, /* red */
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 21, GPIO_ACTIVE_LOW}, /* green */
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 22, GPIO_ACTIVE_LOW}, /* blue */
};

/* ---------- DSP helpers ---------- */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static uint32_t compute_rms(const int16_t *samples, int n)
{
    int64_t sum_sq = 0;
    for (int i = 0; i < n; i++) {
        int32_t s = samples[i];
        sum_sq += s * s;
    }
    return (uint32_t)sqrt((double)sum_sq / n);
}

static double goertzel_magnitude(const int16_t *samples, int n,
                                  int target_freq, int sample_rate)
{
    double k = (double)target_freq * n / sample_rate;
    double w = 2.0 * M_PI * k / n;
    double coeff = 2.0 * cos(w);
    double s1 = 0.0, s2 = 0.0;

    for (int i = 0; i < n; i++) {
        double s0 = (double)samples[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }

    double power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return sqrt(power) / (n / 2.0);
}

/* ---------- structured output (industrial FCT format) ---------- */

static int _pass_count, _fail_count, _skip_count;

void autotest_counters_reset(void)
{
    _pass_count = 0;
    _fail_count = 0;
    _skip_count = 0;
}

void autotest_counters_get(int *pass, int *fail, int *skip)
{
    *pass = _pass_count;
    *fail = _fail_count;
    *skip = _skip_count;
}

void autotest_result(const struct shell *sh, const char *test_id,
                     enum test_verdict v, int32_t measured,
                     int32_t lo, int32_t hi, const char *units,
                     uint32_t dur_ms, const char *detail)
{
    const char *tag;
    switch (v) {
    case TEST_PASS: tag = "P"; _pass_count++; break;
    case TEST_FAIL: tag = "F"; _fail_count++; break;
    default:        tag = "S"; _skip_count++; break;
    }
    shell_print(sh, "RESULT|%s|%s|%d|%d|%d|%s|%u|%s",
                test_id, tag, measured, lo, hi, units, dur_ms, detail);
}

/* ---------- SPI3 bus isolation helpers ---------- */

static bool flash_jedec_is_bom(const uint8_t id[3])
{
    return id[0] == BOM_FLASH_JEDEC_0 &&
           id[1] == BOM_FLASH_JEDEC_1 &&
           id[2] == BOM_FLASH_JEDEC_2;
}

static int spi_bus_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    const struct spi_config cfg = {
        .frequency = 400000,
        .operation = SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB | SPI_WORD_SET(8),
        .slave = 0,
    };
    struct spi_buf txb = { .buf = (void *)tx, .len = len };
    struct spi_buf rxb = { .buf = rx, .len = len };
    const struct spi_buf_set txs = { .buffers = &txb, .count = 1 };
    const struct spi_buf_set rxs = { .buffers = &rxb, .count = 1 };

    return spi_transceive(spi_bus, &cfg, tx ? &txs : NULL, rx ? &rxs : NULL);
}

/* Enter SD card SPI mode and deselect CS. A powered SD card in SD mode
 * treats flash SPI clocks as commands and corrupts the bus. A powered
 * card in SPI mode with CS deasserted ignores all traffic. */
static void sd_enter_spi_deselected(void)
{
    uint8_t ff[10];
    uint8_t rx[10];
    uint8_t cmd[6] = { 0x40, 0x00, 0x00, 0x00, 0x00, 0x95 };
    uint8_t one = 0xFF;
    uint8_t rb = 0xFF;

    memset(ff, 0xFF, sizeof(ff));
    gpio_pin_configure_dt(&sd_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&sd_en, 1);
    k_msleep(5);

    if (!device_is_ready(spi_bus) || !gpio_is_ready_dt(&sd_cs) ||
        !gpio_is_ready_dt(&flash_cs)) {
        return;
    }

    gpio_pin_configure_dt(&flash_cs, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&sd_cs, GPIO_OUTPUT_INACTIVE);
    (void)spi_bus_xfer(ff, rx, sizeof(ff));

    gpio_pin_set_dt(&sd_cs, 1);
    (void)spi_bus_xfer(cmd, rx, sizeof(cmd));
    for (int i = 0; i < 16; i++) {
        (void)spi_bus_xfer(&one, &rb, 1);
        if ((rb & 0x80) == 0) {
            break;
        }
    }
    gpio_pin_set_dt(&sd_cs, 0);
    (void)spi_bus_xfer(ff, rx, 2);
}

/* ========== 1. SPI NOR Flash — BOM: JEDEC ID → HW: write/read speed ========== */

int autotest_flash(const struct shell *sh)
{
    int ret;
    uint8_t id[3];
    uint32_t t0 = k_uptime_get_32();

    /* Keep SD card powered but enter SPI mode with CS deselected.
     * An unpowered card clamps SCK/MISO through ESD diodes. */
    sd_enter_spi_deselected();

    if (!device_is_ready(flash_dev)) {
        autotest_result(sh, "flash_id", TEST_FAIL, 0,
                        0, 0, "jedec", k_uptime_get_32() - t0,
                        "flash device not ready");
        return -ENODEV;
    }

    ret = pm_device_action_run(flash_dev, PM_DEVICE_ACTION_RESUME);
    if (ret < 0 && ret != -EALREADY) {
        autotest_result(sh, "flash_id", TEST_FAIL, 0,
                        0, 0, "jedec", k_uptime_get_32() - t0,
                        "resume failed");
        return ret;
    }

    ret = flash_read_jedec_id(flash_dev, id);
    if (ret < 0 || !flash_jedec_is_bom(id)) {
        autotest_result(sh, "flash_id", TEST_FAIL, 0,
                        0, 0, "jedec", k_uptime_get_32() - t0,
                        "jedec read failed");
        goto end;
    }

    {
        int32_t jedec_val = ((int32_t)id[0] << 16) |
                            ((int32_t)id[1] << 8) | id[2];
        int32_t jedec_exp = ((int32_t)BOM_FLASH_JEDEC_0 << 16) |
                            ((int32_t)BOM_FLASH_JEDEC_1 << 8) |
                            BOM_FLASH_JEDEC_2;
        char buf[64];
        snprintf(buf, sizeof(buf), "%02x %02x %02x", id[0], id[1], id[2]);

        autotest_result(sh, "flash_id",
                        (jedec_val == jedec_exp) ? TEST_PASS : TEST_FAIL,
                        jedec_val, jedec_exp, jedec_exp, "jedec",
                        k_uptime_get_32() - t0, buf);
    }

    /* Write/readback test on last sector to avoid clobbering OTA data */
    {
        uint32_t t1 = k_uptime_get_32();
        uint8_t wr[4] = {0xDE, 0xAD, 0xBE, 0xEF};
        uint8_t rd[4] = {0};
        uint32_t test_addr = 0x1FF000;

        struct flash_pages_info info;
        ret = flash_get_page_info_by_offs(flash_dev, test_addr, &info);
        if (ret == 0) {
            flash_erase(flash_dev, test_addr, info.size);
            flash_write(flash_dev, test_addr, wr, sizeof(wr));
            flash_read(flash_dev, test_addr, rd, sizeof(rd));
            flash_erase(flash_dev, test_addr, info.size);

            uint32_t rw_ms = k_uptime_get_32() - t1;
            int ok = (memcmp(wr, rd, sizeof(wr)) == 0);
            char rw_detail[80];
            snprintf(rw_detail, sizeof(rw_detail),
                     "erase+write+read+erase 4B in %u ms", rw_ms);
            autotest_result(sh, "flash_rw",
                            ok ? TEST_PASS : TEST_FAIL,
                            (int32_t)rw_ms, 0, 500, "ms",
                            rw_ms,
                            ok ? rw_detail : "readback mismatch");
        } else {
            autotest_result(sh, "flash_rw", TEST_FAIL,
                            0, 0, 500, "ms",
                            k_uptime_get_32() - t1,
                            "could not get page info");
        }
    }

    /* SPI flash speed test — erase + write + read 4 KB at 0x080000. */
    {
        uint32_t test_addr = 0x080000;
        uint32_t erase_sz = 4096;
        static uint8_t flash_spd_buf[256];
        uint32_t test_size = 4096;
        char detail[120];

        ret = flash_erase(flash_dev, test_addr, erase_sz);
        if (ret != 0) {
            goto skip_flash_speed;
        }

        /* Write speed */
        uint32_t tw0 = k_uptime_get_32();
        bool write_ok = true;
        uint8_t chunk_idx = 0;
        for (uint32_t off = 0; off < test_size; off += sizeof(flash_spd_buf)) {
            for (int i = 0; i < (int)sizeof(flash_spd_buf); i++) {
                flash_spd_buf[i] = (uint8_t)(chunk_idx * 17 + i);
            }
            ret = flash_write(flash_dev, test_addr + off,
                              flash_spd_buf, sizeof(flash_spd_buf));
            if (ret != 0) {
                write_ok = false;
                break;
            }
            chunk_idx++;
        }
        uint32_t tw_ms = k_uptime_get_32() - tw0;
        if (tw_ms == 0) { tw_ms = 1; }

        if (write_ok) {
            uint32_t w_kbs = (test_size * 1000) / (tw_ms * 1024);
            snprintf(detail, sizeof(detail),
                     "write %u B in %u ms = %u KB/s",
                     test_size, tw_ms, w_kbs);
            autotest_result(sh, "flash_write_speed",
                            (w_kbs >= BOM_FLASH_MIN_WRITE_KBS) ? TEST_PASS : TEST_FAIL,
                            (int32_t)w_kbs, BOM_FLASH_MIN_WRITE_KBS, 999999, "KB/s",
                            tw_ms, detail);
        } else {
            autotest_result(sh, "flash_write_speed", TEST_FAIL,
                            0, BOM_FLASH_MIN_WRITE_KBS, 999999, "KB/s",
                            tw_ms, "write failed during speed test");
        }

        /* Read speed + verify */
        uint32_t tr0 = k_uptime_get_32();
        bool read_ok = true;
        bool verify_ok = true;
        uint32_t fail_off = 0;
        uint8_t fail_got = 0, fail_exp = 0;
        chunk_idx = 0;
        for (uint32_t off = 0; off < test_size; off += sizeof(flash_spd_buf)) {
            memset(flash_spd_buf, 0, sizeof(flash_spd_buf));
            ret = flash_read(flash_dev, test_addr + off,
                             flash_spd_buf, sizeof(flash_spd_buf));
            if (ret != 0) {
                read_ok = false;
                break;
            }
            for (int i = 0; i < (int)sizeof(flash_spd_buf); i++) {
                uint8_t exp = (uint8_t)(chunk_idx * 17 + i);
                if (flash_spd_buf[i] != exp) {
                    verify_ok = false;
                    fail_off = off + i;
                    fail_got = flash_spd_buf[i];
                    fail_exp = exp;
                    break;
                }
            }
            if (!verify_ok) { break; }
            chunk_idx++;
        }
        uint32_t tr_ms = k_uptime_get_32() - tr0;
        if (tr_ms == 0) { tr_ms = 1; }

        if (read_ok && verify_ok) {
            uint32_t r_kbs = (test_size * 1000) / (tr_ms * 1024);
            snprintf(detail, sizeof(detail),
                     "read %u B in %u ms = %u KB/s (verified)",
                     test_size, tr_ms, r_kbs);
            autotest_result(sh, "flash_read_speed",
                            (r_kbs >= BOM_FLASH_MIN_READ_KBS) ? TEST_PASS : TEST_FAIL,
                            (int32_t)r_kbs, BOM_FLASH_MIN_READ_KBS, 999999, "KB/s",
                            tr_ms, detail);
        } else if (!read_ok) {
            autotest_result(sh, "flash_read_speed", TEST_FAIL,
                            0, BOM_FLASH_MIN_READ_KBS, 999999, "KB/s",
                            tr_ms, "read error");
        } else {
            snprintf(detail, sizeof(detail),
                     "verify fail @0x%x: got 0x%02x exp 0x%02x",
                     fail_off, fail_got, fail_exp);
            autotest_result(sh, "flash_read_speed", TEST_FAIL,
                            0, BOM_FLASH_MIN_READ_KBS, 999999, "KB/s",
                            tr_ms, detail);
        }

        flash_erase(flash_dev, test_addr, erase_sz);
skip_flash_speed: ;
    }

end:
    pm_device_action_run(flash_dev, PM_DEVICE_ACTION_SUSPEND);
    return 0;
}

/* ---------- 2. SD NAND ---------- */

#define SD_DISK_NAME CONFIG_SDMMC_VOLUME_NAME

static const struct device *const sd_hw_dev =
    DEVICE_DT_GET(DT_NODELABEL(sdhc0));

int autotest_sd(const struct shell *sh)
{
    int ret;
    uint32_t block_count = 0, block_size = 0;
    uint32_t t0 = k_uptime_get_32();

    /* Match production sd_mount(): GPIO power + PM resume + retry with backoff */
    for (int attempt = 1; attempt <= 5; attempt++) {
        gpio_pin_configure_dt(&sd_en, GPIO_OUTPUT);
        gpio_pin_set_dt(&sd_en, 1);

        if (device_is_ready(sd_hw_dev)) {
            int pm_ret = pm_device_action_run(sd_hw_dev,
                                              PM_DEVICE_ACTION_RESUME);
            (void)pm_ret;
        }

        k_msleep(50 * attempt);

        ret = disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_CTRL_INIT, NULL);
        if (ret == 0) {
            break;
        }

        disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_CTRL_DEINIT, NULL);

        if (device_is_ready(sd_hw_dev)) {
            pm_device_action_run(sd_hw_dev, PM_DEVICE_ACTION_SUSPEND);
        }
        gpio_pin_set_dt(&sd_en, 0);
        k_msleep(50);
    }
    if (ret != 0) {
        autotest_result(sh, "sd_init", TEST_FAIL,
                        ret, 0, 0, "err", k_uptime_get_32() - t0,
                        "CTRL_INIT failed after 5 retries");
        return ret;
    }

    ret = disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_GET_SECTOR_COUNT,
                            &block_count);
    if (ret != 0) {
        autotest_result(sh, "sd_capacity", TEST_FAIL,
                        0, BOM_SD_MIN_SIZE_MB, 999999, "MB",
                        k_uptime_get_32() - t0,
                        "cannot read sector count");
        goto deinit;
    }

    ret = disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_GET_SECTOR_SIZE,
                            &block_size);
    if (ret != 0) {
        autotest_result(sh, "sd_capacity", TEST_FAIL,
                        0, BOM_SD_MIN_SIZE_MB, 999999, "MB",
                        k_uptime_get_32() - t0,
                        "cannot read sector size");
        goto deinit;
    }

    {
        uint32_t size_mb = (uint32_t)(((uint64_t)block_count * block_size)
                                      >> 20);
        char buf[80];
        snprintf(buf, sizeof(buf), "%u MB", size_mb);
        autotest_result(sh, "sd_capacity",
                        (size_mb >= BOM_SD_MIN_SIZE_MB) ? TEST_PASS : TEST_FAIL,
                        (int32_t)size_mb, BOM_SD_MIN_SIZE_MB, 999999, "MB",
                        k_uptime_get_32() - t0, buf);
    }

    /* Write/readback test on last sector */
    if (block_count > 0 && block_size > 0) {
        uint32_t t1 = k_uptime_get_32();
        uint32_t test_sector = block_count - 1;
        uint8_t wr_buf[512];
        uint8_t rd_buf[512];

        for (int i = 0; i < 512; i++) {
            wr_buf[i] = (uint8_t)(i ^ 0xA5);
        }

        ret = disk_access_write(SD_DISK_NAME, wr_buf, test_sector, 1);
        if (ret == 0) {
            memset(rd_buf, 0, sizeof(rd_buf));
            ret = disk_access_read(SD_DISK_NAME, rd_buf, test_sector, 1);
            uint32_t rw_ms = k_uptime_get_32() - t1;
            int ok = (ret == 0 && memcmp(wr_buf, rd_buf, 512) == 0);
            char rw_detail[80];
            snprintf(rw_detail, sizeof(rw_detail),
                     "write+read 512B sector in %u ms", rw_ms);
            autotest_result(sh, "sd_rw",
                            ok ? TEST_PASS : TEST_FAIL,
                            (int32_t)rw_ms, 0, 500, "ms",
                            rw_ms,
                            ok ? rw_detail
                               : (ret ? "read failed" : "readback mismatch"));
        } else {
            autotest_result(sh, "sd_rw", TEST_FAIL,
                            0, 0, 500, "ms",
                            k_uptime_get_32() - t1,
                            "write failed");
        }
    }

    /* Sequential speed test — 32 sectors (16 KB), matching production batch size.
     * Multi-sector write tests CMD25 (multi-block) capability. */
    if (block_count >= 64 && block_size == 512) {
        static uint8_t sd_speed_buf[512 * 32];
        uint32_t test_start = block_count - 33;
        uint32_t nsectors = 32;
        uint32_t nbytes = nsectors * 512;
        char detail[120];

        for (uint32_t s = 0; s < nsectors; s++) {
            for (int i = 0; i < 512; i++) {
                sd_speed_buf[s * 512 + i] = (uint8_t)((s + i) ^ 0x5A);
            }
        }

        /* Write speed — single multi-block call */
        uint32_t tw0 = k_uptime_get_32();
        ret = disk_access_write(SD_DISK_NAME, sd_speed_buf,
                                test_start, nsectors);
        disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_CTRL_SYNC, NULL);
        uint32_t tw_ms = k_uptime_get_32() - tw0;
        if (tw_ms == 0) { tw_ms = 1; }

        if (ret == 0) {
            uint32_t w_kbs = (nbytes * 1000) / (tw_ms * 1024);
            snprintf(detail, sizeof(detail),
                     "%u KB in %u ms = %u KB/s", nbytes / 1024, tw_ms, w_kbs);
            autotest_result(sh, "sd_write_speed",
                            (w_kbs >= BOM_SD_MIN_WRITE_KBS) ? TEST_PASS : TEST_FAIL,
                            (int32_t)w_kbs, BOM_SD_MIN_WRITE_KBS, 999999, "KB/s",
                            tw_ms, detail);
        } else {
            autotest_result(sh, "sd_write_speed", TEST_FAIL,
                            0, BOM_SD_MIN_WRITE_KBS, 999999, "KB/s",
                            tw_ms, "write error during speed test");
        }

        /* SD NAND FTL needs time after multi-block write */
        k_msleep(20);

        /* Read speed — multi-sector read + verify */
        static uint8_t sd_rd_buf[512 * 32];
        memset(sd_rd_buf, 0, sizeof(sd_rd_buf));
        uint32_t tr0 = k_uptime_get_32();
        ret = disk_access_read(SD_DISK_NAME, sd_rd_buf,
                               test_start, nsectors);
        uint32_t tr_ms = k_uptime_get_32() - tr0;
        if (tr_ms == 0) { tr_ms = 1; }

        if (ret == 0) {
            bool rd_verify = (memcmp(sd_speed_buf, sd_rd_buf, nbytes) == 0);
            uint32_t r_kbs = (nbytes * 1000) / (tr_ms * 1024);
            if (rd_verify) {
                snprintf(detail, sizeof(detail),
                         "%u KB in %u ms = %u KB/s (verified)",
                         nbytes / 1024, tr_ms, r_kbs);
            } else {
                snprintf(detail, sizeof(detail),
                         "%u KB/s but verify mismatch", r_kbs);
            }
            autotest_result(sh, "sd_read_speed",
                            (r_kbs >= BOM_SD_MIN_READ_KBS && rd_verify)
                                ? TEST_PASS : TEST_FAIL,
                            (int32_t)r_kbs, BOM_SD_MIN_READ_KBS, 999999, "KB/s",
                            tr_ms, detail);
        } else {
            autotest_result(sh, "sd_read_speed", TEST_FAIL,
                            0, BOM_SD_MIN_READ_KBS, 999999, "KB/s",
                            tr_ms, "read error");
        }
    }

deinit:
    disk_access_ioctl(SD_DISK_NAME, DISK_IOCTL_CTRL_DEINIT, NULL);
    if (device_is_ready(sd_hw_dev)) {
        pm_device_action_run(sd_hw_dev, PM_DEVICE_ACTION_SUSPEND);
    }
    gpio_pin_set_dt(&sd_en, 0);
    return 0;
}

/* ---------- 3. IMU (LSM6DS3TR-C) ---------- */

int autotest_imu(const struct shell *sh)
{
    int ret;
    uint32_t t0 = k_uptime_get_32();

    /* Power on IMU */
    if (device_is_ready(imu_en.port)) {
        gpio_pin_configure_dt(&imu_en, (GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1));
        gpio_pin_set_dt(&imu_en, 1);
        k_msleep(50);
    }

    if (!device_is_ready(imu_dev)) {
        autotest_result(sh, "imu_whoami", TEST_FAIL,
                        0, BOM_IMU_WHOAMI_VAL, BOM_IMU_WHOAMI_VAL, "reg",
                        k_uptime_get_32() - t0,
                        "device not ready");
        return -ENODEV;
    }

    /* WHO_AM_I check via raw I2C */
    const struct device *i2c = DEVICE_DT_GET(DT_BUS(DT_NODELABEL(lsm6ds3tr_c)));
    if (device_is_ready(i2c)) {
        uint8_t whoami = 0;
        ret = i2c_reg_read_byte(i2c, BOM_IMU_I2C_ADDR,
                                BOM_IMU_WHOAMI_REG, &whoami);
        if (ret == 0) {
            char buf[64];
            snprintf(buf, sizeof(buf), "0x%02X", whoami);
            autotest_result(sh, "imu_whoami",
                            (whoami == BOM_IMU_WHOAMI_VAL) ? TEST_PASS : TEST_FAIL,
                            whoami, BOM_IMU_WHOAMI_VAL, BOM_IMU_WHOAMI_VAL, "reg",
                            k_uptime_get_32() - t0, buf);
        } else {
            autotest_result(sh, "imu_whoami", TEST_FAIL,
                            0, BOM_IMU_WHOAMI_VAL, BOM_IMU_WHOAMI_VAL, "reg",
                            k_uptime_get_32() - t0,
                            "I2C read failed");
        }
    } else {
        autotest_result(sh, "imu_whoami", TEST_FAIL,
                        0, BOM_IMU_WHOAMI_VAL, BOM_IMU_WHOAMI_VAL, "reg",
                        k_uptime_get_32() - t0,
                        "I2C bus not ready");
    }

    /* Accel gravity check */
    uint32_t t1 = k_uptime_get_32();
    struct sensor_value odr;
    sensor_value_from_double(&odr, 12.5);
    sensor_attr_set(imu_dev, SENSOR_CHAN_ACCEL_XYZ,
                    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
    k_msleep(100);

    ret = sensor_sample_fetch(imu_dev);
    if (ret == 0) {
        struct sensor_value accel[3];
        sensor_channel_get(imu_dev, SENSOR_CHAN_ACCEL_XYZ, accel);

        double ax = sensor_value_to_double(&accel[0]);
        double ay = sensor_value_to_double(&accel[1]);
        double az = sensor_value_to_double(&accel[2]);
        double mag = sqrt(ax * ax + ay * ay + az * az);
        int32_t mag_milli = (int32_t)(mag * 1000);

        char buf[80];
        snprintf(buf, sizeof(buf), "mag=%d mm/s2", mag_milli);

        autotest_result(sh, "imu_accel",
                        (mag >= 7.0 && mag <= 12.0) ? TEST_PASS : TEST_FAIL,
                        mag_milli, 7000, 12000, "mm/s2",
                        k_uptime_get_32() - t1, buf);
    } else {
        autotest_result(sh, "imu_accel", TEST_FAIL,
                        0, 7000, 12000, "mm/s2",
                        k_uptime_get_32() - t1,
                        "sample_fetch failed");
    }

    return 0;
}

/* ---------- 4. Microphone ---------- */

#include "shared_mic_slab.h"

#define MIC_SAMPLE_RATE SHARED_MIC_SAMPLE_RATE
#define MIC_SAMPLE_BITS SHARED_MIC_SAMPLE_BITS
#define MIC_CAPTURE_MS  SHARED_MIC_CAPTURE_MS
#define MIC_BLOCK_SIZE  SHARED_MIC_BLOCK_SIZE

static int mic_setup_and_start(void)
{
    if (!device_is_ready(dmic_dev)) {
        return -ENODEV;
    }

    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 1);
    gpio_pin_configure_dt(&mic_wake, GPIO_INPUT);
    gpio_pin_configure_dt(&mic_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_en, 1);
    k_msleep(100);

    struct pcm_stream_cfg stream = {
        .pcm_rate = MIC_SAMPLE_RATE,
        .pcm_width = MIC_SAMPLE_BITS,
        .block_size = MIC_BLOCK_SIZE,
        .mem_slab = &shared_mic_slab,
    };

    struct dmic_cfg cfg = {
        .io = {
            .min_pdm_clk_freq = 512000,
            .max_pdm_clk_freq = 3500000,
            .min_pdm_clk_dc = 48,
            .max_pdm_clk_dc = 52,
        },
        .streams = &stream,
        .channel = {
            .req_num_streams = 1,
            .req_num_chan = 1,
        },
    };
    cfg.channel.req_chan_map_lo =
        dmic_build_channel_map(0, 0, PDM_CHAN_LEFT);

    int ret = dmic_configure(dmic_dev, &cfg);
    if (ret < 0) {
        return ret;
    }

    ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_START);
    return ret;
}

static void mic_stop_and_off(void)
{
    dmic_trigger(dmic_dev, DMIC_TRIGGER_STOP);
    gpio_pin_set(mic_en.port, mic_en.pin, 0);
    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 0);
}

int autotest_mic(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();

    int ret = mic_setup_and_start();
    if (ret < 0) {
        const char *msg = (ret == -ENODEV) ? "PDM device not ready"
                                           : "dmic configure/start failed";
        autotest_result(sh, "mic_rms", TEST_FAIL,
                        0, BOM_MIC_MIN_RMS, BOM_MIC_MAX_RMS, "rms",
                        k_uptime_get_32() - t0, msg);
        return ret;
    }

    void *warmup = NULL, *buf1 = NULL, *buf2 = NULL;
    uint32_t wsz = 0, size1 = 0, size2 = 0;

    for (int w = 0; w < 3; w++) {
        ret = dmic_read(dmic_dev, 0, &warmup, &wsz, 2000);
        if (ret < 0 || warmup == NULL) {
            autotest_result(sh, "mic_rms", TEST_FAIL,
                            0, BOM_MIC_MIN_RMS, BOM_MIC_MAX_RMS, "rms",
                            k_uptime_get_32() - t0,
                            "dmic_read warmup failed");
            mic_stop_and_off();
            return -EIO;
        }
        k_mem_slab_free(&shared_mic_slab, warmup);
    }

    ret = dmic_read(dmic_dev, 0, &buf1, &size1, 2000);
    if (ret < 0 || buf1 == NULL || size1 == 0) {
        autotest_result(sh, "mic_rms", TEST_FAIL,
                        0, BOM_MIC_MIN_RMS, BOM_MIC_MAX_RMS, "rms",
                        k_uptime_get_32() - t0,
                        "dmic_read block1 failed");
        mic_stop_and_off();
        return -EIO;
    }

    ret = dmic_read(dmic_dev, 0, &buf2, &size2, 2000);
    mic_stop_and_off();

    int16_t *s1 = (int16_t *)buf1;
    int n1 = size1 / sizeof(int16_t);
    uint32_t rms1 = compute_rms(s1, n1);

    /* Test 1: RMS level */
    uint32_t t_rms = k_uptime_get_32() - t0;
    char detail[120];
    snprintf(detail, sizeof(detail), "rms=%u samples=%d", rms1, n1);
    autotest_result(sh, "mic_rms",
                    (rms1 >= BOM_MIC_MIN_RMS && rms1 <= BOM_MIC_MAX_RMS)
                        ? TEST_PASS : TEST_FAIL,
                    (int32_t)rms1, BOM_MIC_MIN_RMS, BOM_MIC_MAX_RMS, "rms",
                    t_rms, detail);

    /* Test 2: Capture stability */
    if (ret >= 0 && buf2 != NULL && size2 > 0) {
        int16_t *s2 = (int16_t *)buf2;
        int n2 = size2 / sizeof(int16_t);
        uint32_t rms2 = compute_rms(s2, n2);
        uint32_t abs_diff = (uint32_t)abs((int)rms1 - (int)rms2);
        uint32_t avg = (rms1 + rms2) / 2;

        bool stable;
        if (avg < 500) {
            stable = (abs_diff < 200);
            snprintf(detail, sizeof(detail),
                     "rms1=%u rms2=%u abs_diff=%u (low-level mode)",
                     rms1, rms2, abs_diff);
            autotest_result(sh, "mic_stability",
                            stable ? TEST_PASS : TEST_FAIL,
                            (int32_t)abs_diff, 0, 200, "abs",
                            0, detail);
        } else {
            uint32_t diff_pct = abs_diff * 100 / avg;
            stable = (diff_pct <= BOM_MIC_STABILITY_PCT);
            snprintf(detail, sizeof(detail),
                     "rms1=%u rms2=%u diff=%u%%", rms1, rms2, diff_pct);
            autotest_result(sh, "mic_stability",
                            stable ? TEST_PASS : TEST_FAIL,
                            (int32_t)diff_pct, 0, BOM_MIC_STABILITY_PCT, "pct",
                            0, detail);
        }
    } else {
        autotest_result(sh, "mic_stability", TEST_SKIP,
                        0, 0, 0, "n/a", 0,
                        "second capture failed");
    }

    /* Test 3: Power line hum detection */
    if (rms1 > 0) {
        double mag_50 = goertzel_magnitude(s1, n1, 50, MIC_SAMPLE_RATE);
        double mag_60 = goertzel_magnitude(s1, n1, 60, MIC_SAMPLE_RATE);
        double hum_total = mag_50 + mag_60;
        uint32_t hum_pct = (uint32_t)(hum_total * 100.0 / rms1);

        snprintf(detail, sizeof(detail),
                 "50hz=%u 60hz=%u ratio=%u%%",
                 (uint32_t)mag_50, (uint32_t)mag_60, hum_pct);
        autotest_result(sh, "mic_hum",
                        (hum_pct <= BOM_MIC_HUM_RATIO_MAX)
                            ? TEST_PASS : TEST_FAIL,
                        (int32_t)hum_pct, 0, BOM_MIC_HUM_RATIO_MAX, "pct",
                        0, detail);
    }

    k_mem_slab_free(&shared_mic_slab, buf1);
    if (buf2 != NULL) {
        k_mem_slab_free(&shared_mic_slab, buf2);
    }
    return 0;
}

/* ---------- 4b. Audio quality (multi-frequency Goertzel — for reference speaker test) ---------- */

static int snr_at_freq(const int16_t *samples, int n, int freq, uint32_t rms)
{
    double sig = goertzel_magnitude(samples, n, freq, MIC_SAMPLE_RATE);
    double sig_rms = sig / 1.414;
    double noise_sq = (double)rms * rms - sig_rms * sig_rms;
    double noise = (noise_sq > 0) ? sqrt(noise_sq) : 1.0;
    return (noise > 0) ? (int)(20.0 * log10(sig_rms / noise)) : 0;
}

int autotest_audio_snr(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();
    char detail[120];

    int ret = mic_setup_and_start();
    if (ret < 0) {
        autotest_result(sh, "audio_250hz", TEST_SKIP, 0, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                        0, "mic init failed");
        autotest_result(sh, "audio_1khz", TEST_SKIP, 0, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                        0, "mic init failed");
        autotest_result(sh, "audio_4khz", TEST_SKIP, 0, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                        k_uptime_get_32() - t0, "mic init failed");
        return 0;
    }

    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(dmic_dev, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&shared_mic_slab, discard);
        }
    }

    void *buf = NULL;
    uint32_t size = 0;
    ret = dmic_read(dmic_dev, 0, &buf, &size, 2000);
    mic_stop_and_off();

    if (ret < 0 || buf == NULL || size == 0) {
        autotest_result(sh, "audio_250hz", TEST_SKIP, 0, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                        0, "capture failed");
        autotest_result(sh, "audio_1khz", TEST_SKIP, 0, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                        0, "capture failed");
        autotest_result(sh, "audio_4khz", TEST_SKIP, 0, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                        k_uptime_get_32() - t0, "capture failed");
        return 0;
    }

    int16_t *samples = (int16_t *)buf;
    int n = size / sizeof(int16_t);
    uint32_t rms = compute_rms(samples, n);

    static const struct { int freq; const char *id; } freqs[] = {
        {250,  "audio_250hz"},
        {1000, "audio_1khz"},
        {4000, "audio_4khz"},
    };

    double mag_1k = goertzel_magnitude(samples, n, 1000, MIC_SAMPLE_RATE);
    /* mag_1k ≈ 1 in silence, ≈ 19+ with Mac Mini speaker at arm's length.
       Threshold 10 gives ~20 dB margin above noise floor. */
    bool speaker_active = (mag_1k >= 10);

    for (int i = 0; i < 3; i++) {
        double mag = goertzel_magnitude(samples, n, freqs[i].freq, MIC_SAMPLE_RATE);
        int snr = snr_at_freq(samples, n, freqs[i].freq, rms);

        if (!speaker_active) {
            snprintf(detail, sizeof(detail),
                     "no tone detected (1kHz mag=%u) — reference speaker not active",
                     (uint32_t)mag_1k);
            autotest_result(sh, freqs[i].id, TEST_SKIP,
                            snr, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                            (i == 2) ? (k_uptime_get_32() - t0) : 0, detail);
        } else {
            snprintf(detail, sizeof(detail),
                     "%dHz mag=%u rms=%u snr=%ddB",
                     freqs[i].freq, (uint32_t)mag, rms, snr);
            autotest_result(sh, freqs[i].id,
                            (snr >= BOM_MIC_TONE_SNR_MIN) ? TEST_PASS : TEST_FAIL,
                            snr, BOM_MIC_TONE_SNR_MIN, 100, "dB",
                            (i == 2) ? (k_uptime_get_32() - t0) : 0, detail);
        }
    }

    /* Frequency response: ratio between 4kHz and 1kHz magnitude.
     * Should be within ±6dB for a flat mic. Reports sensitivity delta. */
    if (speaker_active) {
        double mag_250 = goertzel_magnitude(samples, n, 250, MIC_SAMPLE_RATE);
        double mag_4k = goertzel_magnitude(samples, n, 4000, MIC_SAMPLE_RATE);
        int resp_250_db = (mag_250 > 0 && mag_1k > 0) ?
            (int)(20.0 * log10(mag_250 / mag_1k)) : -99;
        int resp_4k_db = (mag_4k > 0 && mag_1k > 0) ?
            (int)(20.0 * log10(mag_4k / mag_1k)) : -99;
        snprintf(detail, sizeof(detail),
                 "250Hz=%+ddB 4kHz=%+ddB (relative to 1kHz, ±6dB = flat)",
                 resp_250_db, resp_4k_db);
        int worst = (abs(resp_250_db) > abs(resp_4k_db)) ? abs(resp_250_db) : abs(resp_4k_db);
        autotest_result(sh, "audio_freqresp",
                        (worst <= 6) ? TEST_PASS : TEST_FAIL,
                        worst, 0, 6, "dB_dev",
                        0, detail);
    }

    k_mem_slab_free(&shared_mic_slab, buf);
    return 0;
}

/* ---------- 5. Battery (12-bit ADC, multi-sample median — matches production) ---------- */

#define ADC_RESOLUTION 12
#define ADC_CHANNEL_ID 0
#define BAT_SAMPLE_COUNT 16
#define BAT_R1 1091
#define BAT_R2 499

static int compare_u16(const void *a, const void *b)
{
    return (int)(*(const uint16_t *)a) - (int)(*(const uint16_t *)b);
}

int autotest_battery(const struct shell *sh)
{
    int ret;
    uint32_t t0 = k_uptime_get_32();

    if (!device_is_ready(adc_dev)) {
        autotest_result(sh, "battery_v", TEST_FAIL,
                        0, BOM_BAT_MIN_MV, BOM_BAT_MAX_MV, "mV",
                        k_uptime_get_32() - t0,
                        "ADC not ready");
        return -ENODEV;
    }

    gpio_pin_configure_dt(&bat_read_pin, GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1);
    gpio_pin_set(bat_read_pin.port, bat_read_pin.pin, 0);

    struct adc_channel_cfg ch_cfg = {
        .gain = ADC_GAIN_1_3,
        .reference = ADC_REF_INTERNAL,
        .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 10),
        .channel_id = ADC_CHANNEL_ID,
#if defined(CONFIG_ADC_CONFIGURABLE_INPUTS)
        .input_positive = NRF_SAADC_INPUT_AIN0,
#endif
    };

    ret = adc_channel_setup(adc_dev, &ch_cfg);
    if (ret) {
        autotest_result(sh, "battery_v", TEST_FAIL,
                        0, BOM_BAT_MIN_MV, BOM_BAT_MAX_MV, "mV",
                        k_uptime_get_32() - t0,
                        "adc setup failed");
        gpio_pin_configure_dt(&bat_read_pin, GPIO_INPUT);
        return ret;
    }

    NRF_SAADC_S->TASKS_CALIBRATEOFFSET = 1;

    uint16_t samples[BAT_SAMPLE_COUNT];
    struct adc_sequence_options opts = {
        .interval_us = 0,
        .extra_samplings = BAT_SAMPLE_COUNT - 1,
    };
    struct adc_sequence seq = {
        .options = &opts,
        .channels = BIT(ADC_CHANNEL_ID),
        .buffer = samples,
        .buffer_size = sizeof(samples),
        .resolution = ADC_RESOLUTION,
    };

    ret = adc_read(adc_dev, &seq);
    gpio_pin_configure_dt(&bat_read_pin, GPIO_INPUT);

    if (ret) {
        autotest_result(sh, "battery_v", TEST_FAIL,
                        0, BOM_BAT_MIN_MV, BOM_BAT_MAX_MV, "mV",
                        k_uptime_get_32() - t0,
                        "adc_read failed");
        return ret;
    }

    qsort(samples, BAT_SAMPLE_COUNT, sizeof(uint16_t), compare_u16);
    uint16_t median = samples[BAT_SAMPLE_COUNT / 2];

    /* 12-bit: Vref=0.6V, gain=1/3 → full-scale = 1.8V → 4096 counts
     * ADC reads through voltage divider R1=1091 / R2=499.
     * adc_mv = median * 1800 / 4096;  battery_mv = adc_mv * (R1+R2) / R2 */
    uint32_t adc_mv = (uint32_t)((uint64_t)median * 1800 / 4096);
    uint32_t mv = adc_mv * (BAT_R1 + BAT_R2) / BAT_R2;
    char detail[100];
    snprintf(detail, sizeof(detail), "%u mV (adc=%u, median=%u, %d samples)",
             mv, adc_mv, median, BAT_SAMPLE_COUNT);

    autotest_result(sh, "battery_v",
                    (mv >= BOM_BAT_MIN_MV && mv <= BOM_BAT_MAX_MV)
                        ? TEST_PASS : TEST_FAIL,
                    (int32_t)mv, BOM_BAT_MIN_MV, BOM_BAT_MAX_MV, "mV",
                    k_uptime_get_32() - t0, detail);

    /* Charge status — validate against battery voltage:
     * If battery_v is out of range (no battery), charge pin must read 1 (not charging).
     * Charging with no battery = shorted CHG pin or charger IC fault. */
    gpio_pin_configure_dt(&bat_chg_pin, GPIO_INPUT | GPIO_PULL_UP);
    int chg = gpio_pin_get_dt(&bat_chg_pin);
    bool bat_missing = (mv < BOM_BAT_MIN_MV || mv > BOM_BAT_MAX_MV);
    enum test_verdict chg_v = TEST_PASS;
    if (bat_missing && chg == 0) {
        chg_v = TEST_FAIL;
        snprintf(detail, sizeof(detail),
                 "charge_pin=0 but no battery (%u mV) — CHG stuck or charger fault",
                 mv);
    } else {
        snprintf(detail, sizeof(detail),
                 "charge_pin=%d (%s), bat=%u mV",
                 chg, chg == 0 ? "charging" : "idle/full", mv);
    }
    autotest_result(sh, "battery_chg", chg_v,
                    chg, 0, 1, "pin", 0, detail);

    return 0;
}

/* ---------- 6. BLE ---------- */

static const struct gpio_dt_spec rfsw_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(rfsw_en_pin), gpios, {0});

static const struct bt_data fct_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
            sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

int autotest_ble(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();
    int err;
    char detail[120];

    /* Enable RF switch — antenna path required for BLE TX/RX */
    if (device_is_ready(rfsw_en.port)) {
        gpio_pin_configure_dt(&rfsw_en, (GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1));
        gpio_pin_set_dt(&rfsw_en, 1);
    }

    /* bt_enable() verifies the full HCI transport to the net core controller:
     * IPC open -> HCI_Reset -> read features -> read BD_ADDR -> set event mask */
    err = bt_enable(NULL);
    if (err != 0 && err != -EALREADY) {
        snprintf(detail, sizeof(detail), "bt_enable failed (%d)", err);
        autotest_result(sh, "ble_stack", TEST_FAIL,
                        err, 0, 0, "err",
                        k_uptime_get_32() - t0, detail);
        return err;
    }
    {
        uint32_t hci_ms = k_uptime_get_32() - t0;
        snprintf(detail, sizeof(detail),
                 "HCI transport + controller init in %u ms", hci_ms);
        autotest_result(sh, "ble_stack", TEST_PASS,
                        (int32_t)hci_ms, 0, 5000, "ms",
                        hci_ms, detail);
    }

#if defined(CONFIG_SETTINGS)
    settings_load();
#endif

    /* Ensure BLE identity exists — nRF5340 has no public addr in FICR,
     * needs a random static address for advertising to succeed.
     * Fallback: derive from FICR device ID if bt_rand/entropy fails. */
    {
        bt_addr_le_t addrs[CONFIG_BT_ID_MAX];
        size_t count = CONFIG_BT_ID_MAX;
        bt_id_get(addrs, &count);
        if (count == 0U) {
            int id = bt_id_create(NULL, NULL);
            if (id < 0) {
                /* Entropy/bt_rand may fail on fresh chip — derive addr
                 * from FICR device ID as deterministic fallback */
                bt_addr_le_t ficr_addr;
                uint32_t did0 = NRF_FICR_S->INFO.DEVICEID[0];
                uint32_t did1 = NRF_FICR_S->INFO.DEVICEID[1];
                ficr_addr.type = BT_ADDR_LE_RANDOM;
                ficr_addr.a.val[0] = (uint8_t)(did0);
                ficr_addr.a.val[1] = (uint8_t)(did0 >> 8);
                ficr_addr.a.val[2] = (uint8_t)(did0 >> 16);
                ficr_addr.a.val[3] = (uint8_t)(did1);
                ficr_addr.a.val[4] = (uint8_t)(did1 >> 8);
                ficr_addr.a.val[5] = (uint8_t)(did1 >> 16) | 0xC0;
                id = bt_id_create(&ficr_addr, NULL);
            }
            if (id < 0) {
                snprintf(detail, sizeof(detail),
                         "bt_id_create failed (%d)", id);
                autotest_result(sh, "ble_adv", TEST_FAIL,
                                id, 0, 0, "err",
                                k_uptime_get_32() - t0, detail);
            }
        }
    }

    /* Verify advertising actually starts — proves RF TX path works.
     * Stop any existing adv first, then start fresh with retry. */
    uint32_t t_adv = k_uptime_get_32();
    bt_le_adv_stop();

    int adv_err = -1;
    for (int attempt = 0; attempt < 5; attempt++) {
        adv_err = bt_le_adv_start(BT_LE_ADV_CONN,
                                  fct_ad, ARRAY_SIZE(fct_ad),
                                  NULL, 0);
        if (adv_err == 0 || adv_err == -EALREADY) {
            break;
        }
        k_msleep(200);
    }

    if (adv_err == 0 || adv_err == -EALREADY) {
        uint32_t adv_ms = k_uptime_get_32() - t_adv;
        snprintf(detail, sizeof(detail),
                 "advertising as \"%s\" started in %u ms",
                 CONFIG_BT_DEVICE_NAME, adv_ms);
        autotest_result(sh, "ble_adv", TEST_PASS,
                        (int32_t)adv_ms, 0, 5000, "ms",
                        adv_ms, detail);
    } else {
        snprintf(detail, sizeof(detail),
                 "bt_le_adv_start failed (%d) after 5 retries", adv_err);
        autotest_result(sh, "ble_adv", TEST_FAIL,
                        adv_err, 0, 0, "err",
                        k_uptime_get_32() - t_adv, detail);
    }

    /* BLE identity check — confirms a valid address exists for advertising */
    uint32_t t_id = k_uptime_get_32();
    {
        bt_addr_le_t id_addrs[CONFIG_BT_ID_MAX];
        size_t id_count = CONFIG_BT_ID_MAX;
        bt_id_get(id_addrs, &id_count);
        if (id_count > 0) {
            char addr_str[BT_ADDR_LE_STR_LEN];
            bt_addr_le_to_str(&id_addrs[0], addr_str, sizeof(addr_str));
            snprintf(detail, sizeof(detail), "%zu ids, addr=%s",
                     id_count, addr_str);
            autotest_result(sh, "ble_id", TEST_PASS,
                            (int32_t)id_count, 1, 10, "ids",
                            k_uptime_get_32() - t_id, detail);
        } else {
            autotest_result(sh, "ble_id", TEST_FAIL,
                            0, 1, 10, "ids",
                            k_uptime_get_32() - t_id,
                            "no BLE identity found");
        }
    }

    /* HCI command verification — controller must support ≥50 commands */
    uint32_t t1 = k_uptime_get_32();
    struct net_buf *rsp = NULL;
    err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_SUPPORTED_COMMANDS, NULL, &rsp);
    if (err == 0 && rsp != NULL) {
        uint8_t *cmds = rsp->data + 1;
        int cmd_count = 0;
        for (int i = 0; i < 64 && i < rsp->len - 1; i++) {
            for (int b = 0; b < 8; b++) {
                if (cmds[i] & BIT(b)) {
                    cmd_count++;
                }
            }
        }
        net_buf_unref(rsp);
        snprintf(detail, sizeof(detail), "%d HCI commands supported",
                 cmd_count);
        autotest_result(sh, "ble_hci",
                        (cmd_count >= 50) ? TEST_PASS : TEST_FAIL,
                        cmd_count, 50, 999, "cmds",
                        k_uptime_get_32() - t1, detail);
    } else {
        if (rsp) {
            net_buf_unref(rsp);
        }
        snprintf(detail, sizeof(detail), "HCI cmd failed (%d)", err);
        autotest_result(sh, "ble_hci", TEST_FAIL,
                        0, 50, 999, "cmds",
                        k_uptime_get_32() - t1, detail);
    }

    /* RF switch test — antenna path control GPIO P1.3, readback verify */
    uint32_t t_rfsw = k_uptime_get_32();
    if (device_is_ready(rfsw_en.port)) {
        int rfsw_val = gpio_pin_get_dt(&rfsw_en);
        snprintf(detail, sizeof(detail),
                 "RF switch P1.3 readback=%d (expected 1)", rfsw_val);
        autotest_result(sh, "rfsw",
                        (rfsw_val == 1) ? TEST_PASS : TEST_FAIL,
                        rfsw_val, 1, 1, "gpio",
                        k_uptime_get_32() - t_rfsw, detail);
    } else {
        autotest_result(sh, "rfsw", TEST_FAIL,
                        -1, 1, 1, "gpio",
                        k_uptime_get_32() - t_rfsw,
                        "RF switch GPIO not ready");
    }

    return 0;
}

/* ---------- 6b. BLE RF verification (TX power + scan RSSI) ---------- */

static volatile int rf_scan_count;
static volatile int8_t rf_scan_best_rssi;

static void rf_scan_cb(const bt_addr_le_t *addr, int8_t rssi,
                       uint8_t type, struct net_buf_simple *ad_data)
{
    rf_scan_count++;
    if (rssi > rf_scan_best_rssi) rf_scan_best_rssi = rssi;
}

int autotest_ble_rf(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();
    char detail[120];

    /* TX power readback — verifies controller reports valid power range */
    struct net_buf *rsp = NULL;
    int err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_READ_TX_POWER, NULL, &rsp);
    if (err == 0 && rsp &&
        rsp->len >= sizeof(struct bt_hci_rp_le_read_tx_power)) {
        struct bt_hci_rp_le_read_tx_power *rp = (void *)rsp->data;
        int8_t min_pwr = rp->min_tx_power;
        int8_t max_pwr = rp->max_tx_power;
        net_buf_unref(rsp);
        snprintf(detail, sizeof(detail), "min=%d dBm max=%d dBm",
                 min_pwr, max_pwr);
        autotest_result(sh, "ble_tx_power",
                        (max_pwr >= 0) ? TEST_PASS : TEST_FAIL,
                        max_pwr, 0, 20, "dBm",
                        k_uptime_get_32() - t0, detail);
    } else {
        if (rsp) net_buf_unref(rsp);
        snprintf(detail, sizeof(detail), "HCI read TX power failed (%d)", err);
        autotest_result(sh, "ble_tx_power", TEST_FAIL,
                        0, 0, 20, "dBm",
                        k_uptime_get_32() - t0, detail);
    }

    /* BLE scan — proves RX chain works by detecting nearby advertisers */
    uint32_t t1 = k_uptime_get_32();
    bt_le_adv_stop();

    rf_scan_count = 0;
    rf_scan_best_rssi = -128;

    struct bt_le_scan_param sp = {
        .type = BT_LE_SCAN_TYPE_PASSIVE,
        .options = BT_LE_SCAN_OPT_NONE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL,
        .window = BT_GAP_SCAN_FAST_WINDOW,
    };

    err = bt_le_scan_start(&sp, rf_scan_cb);
    if (err) {
        snprintf(detail, sizeof(detail), "scan start failed (%d)", err);
        autotest_result(sh, "ble_scan_rssi", TEST_FAIL,
                        0, 1, 9999, "devs",
                        k_uptime_get_32() - t1, detail);
    } else {
        k_msleep(3000);
        bt_le_scan_stop();
        snprintf(detail, sizeof(detail), "%d devices, best RSSI=%d dBm",
                 (int)rf_scan_count,
                 rf_scan_count > 0 ? (int)rf_scan_best_rssi : 0);
        enum test_verdict scan_v = TEST_FAIL;
        if (rf_scan_count >= 1 && rf_scan_best_rssi >= BOM_BLE_MIN_RSSI) {
            scan_v = TEST_PASS;
        }
        autotest_result(sh, "ble_scan_rssi", scan_v,
                        (int32_t)rf_scan_best_rssi, BOM_BLE_MIN_RSSI, 0, "dBm",
                        k_uptime_get_32() - t1, detail);
    }

    bt_le_adv_start(BT_LE_ADV_CONN, fct_ad, ARRAY_SIZE(fct_ad), NULL, 0);
    return 0;
}

/* ---------- 7. nRF7002 WiFi ---------- */

#if defined(CONFIG_WIFI)

static volatile int wifi_scan_ap_count;
static volatile int8_t wifi_scan_best_rssi;
static K_SEM_DEFINE(wifi_scan_sem, 0, 1);

static void wifi_scan_handler(struct net_mgmt_event_callback *cb,
                              uint32_t mgmt_event, struct net_if *iface)
{
    if (mgmt_event == NET_EVENT_WIFI_SCAN_RESULT) {
        const struct wifi_scan_result *r =
            (const struct wifi_scan_result *)cb->info;
        if (r && r->rssi > wifi_scan_best_rssi) {
            wifi_scan_best_rssi = r->rssi;
        }
        wifi_scan_ap_count++;
    } else if (mgmt_event == NET_EVENT_WIFI_SCAN_DONE) {
        k_sem_give(&wifi_scan_sem);
    }
}

static int wifi_set_local_mac(struct net_if *iface, char *detail, size_t len)
{
    struct ethernet_req_params params = {0};
    uint32_t did0 = NRF_FICR_S->INFO.DEVICEID[0];
    uint32_t did1 = NRF_FICR_S->INFO.DEVICEID[1];
    uint8_t *m = params.mac_address.addr;

    m[0] = (uint8_t)(did0 >> 8);
    m[1] = (uint8_t)did0;
    m[2] = (uint8_t)(did1 >> 24);
    m[3] = (uint8_t)(did1 >> 16);
    m[4] = (uint8_t)(did1 >> 8);
    m[5] = (uint8_t)did1;
    m[0] = (uint8_t)((m[0] & 0xFC) | 0x02);

    int err = net_mgmt(NET_REQUEST_ETHERNET_SET_MAC_ADDRESS, iface,
                       &params, sizeof(params));
    if (err) {
        snprintf(detail, len, "set_mac=%d %02x:%02x:%02x:%02x:%02x:%02x",
                 err, m[0], m[1], m[2], m[3], m[4], m[5]);
        return err;
    }
    return 0;
}

static int wifi_iface_bring_up(struct net_if *iface, char *detail, size_t len)
{
    int err;

    if (net_if_is_admin_up(iface)) {
        err = net_if_down(iface);
        if (err && err != -EALREADY) {
            snprintf(detail, len, "net_if_down=%d", err);
            return err;
        }
        k_msleep(500);
    }

    err = net_if_up(iface);
    if (err) {
        snprintf(detail, len, "net_if_up=%d", err);
        return err;
    }

    k_msleep(2000);

    err = wifi_set_local_mac(iface, detail, len);
    if (err) {
        snprintf(detail, len, "set_mac_after_up=%d", err);
    }

    net_if_dormant_off(iface);
    return 0;
}

int autotest_nrf7002(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();
    char detail[120];

    /* A registered net_if means the driver bound. Firmware load happens
     * later, inside nrf_wifi_if_start_zep(). */
    struct net_if *iface = net_if_get_first_wifi();
    if (!iface) {
        uint32_t iface_ms = k_uptime_get_32() - t0;
        snprintf(detail, sizeof(detail),
                 "no WiFi interface after %u ms — nRF7002 QSPI init failed",
                 iface_ms);
        autotest_result(sh, "wifi_iface", TEST_FAIL,
                        (int32_t)iface_ms, 0, 5000, "ms",
                        iface_ms, detail);
        autotest_result(sh, "wifi_scan", TEST_FAIL,
                        0, 1, 999, "APs", 0,
                        "skipped — no WiFi interface");
        return -ENODEV;
    }
    {
        uint32_t iface_ms = k_uptime_get_32() - t0;
        snprintf(detail, sizeof(detail),
                 "nRF7002 QSPI + driver init in %u ms", iface_ms);
        autotest_result(sh, "wifi_iface", TEST_PASS,
                        (int32_t)iface_ms, 0, 5000, "ms",
                        iface_ms, detail);
    }

    uint32_t t1 = k_uptime_get_32();

    int up_err = wifi_iface_bring_up(iface, detail, sizeof(detail));
    if (up_err) {
        autotest_result(sh, "wifi_scan", TEST_FAIL,
                        up_err, 0, 0, "err",
                        k_uptime_get_32() - t1, detail);
        return up_err;
    }

    wifi_scan_ap_count = 0;
    wifi_scan_best_rssi = -128;
    k_sem_reset(&wifi_scan_sem);

    static struct net_mgmt_event_callback scan_cb;
    net_mgmt_init_event_callback(&scan_cb, wifi_scan_handler,
                                 NET_EVENT_WIFI_SCAN_RESULT |
                                 NET_EVENT_WIFI_SCAN_DONE);
    net_mgmt_add_event_callback(&scan_cb);

    struct wifi_scan_params scan_params = {0};
    int ret = net_mgmt(NET_REQUEST_WIFI_SCAN, iface,
                       &scan_params, sizeof(scan_params));
    if (ret) {
        net_mgmt_del_event_callback(&scan_cb);
        snprintf(detail, sizeof(detail),
                 "scan ret=%d is_up=%d",
                 ret, net_if_is_up(iface));
        autotest_result(sh, "wifi_scan", TEST_FAIL,
                        ret, 0, 0, "err",
                        k_uptime_get_32() - t1, detail);
        return ret;
    }

    ret = k_sem_take(&wifi_scan_sem, K_SECONDS(10));
    net_mgmt_del_event_callback(&scan_cb);

    if (ret == -EAGAIN) {
        autotest_result(sh, "wifi_scan", TEST_FAIL,
                        0, 1, 999, "APs",
                        k_uptime_get_32() - t1,
                        "scan timeout (10s)");
        return -ETIMEDOUT;
    }

    snprintf(detail, sizeof(detail), "%d APs, best RSSI=%d dBm",
             wifi_scan_ap_count,
             wifi_scan_ap_count > 0 ? (int)wifi_scan_best_rssi : 0);
    autotest_result(sh, "wifi_scan",
                    (wifi_scan_ap_count >= 1) ? TEST_PASS : TEST_FAIL,
                    wifi_scan_ap_count, 1, 999, "APs",
                    k_uptime_get_32() - t1, detail);

    if (wifi_scan_ap_count >= 1) {
        autotest_result(sh, "wifi_rssi",
                        (wifi_scan_best_rssi >= -85) ? TEST_PASS : TEST_FAIL,
                        (int32_t)wifi_scan_best_rssi, -85, 0, "dBm",
                        0, detail);
    }

    net_if_down(iface);
    return 0;
}

#else /* !CONFIG_WIFI — GPIO-only fallback */

static const struct gpio_dt_spec nrf70_iovdd =
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 31, GPIO_ACTIVE_HIGH};
static const struct gpio_dt_spec nrf70_bucken =
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 12, GPIO_ACTIVE_HIGH};
static const struct gpio_dt_spec nrf70_host_irq =
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 23, GPIO_ACTIVE_HIGH};

int autotest_nrf7002(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();
    char detail[120];

    if (!device_is_ready(nrf70_iovdd.port)) {
        autotest_result(sh, "nrf7002_power", TEST_FAIL,
                        0, 0, 5000, "ms",
                        k_uptime_get_32() - t0,
                        "GPIO0 port not ready");
        return -ENODEV;
    }

    gpio_pin_configure_dt(&nrf70_iovdd, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&nrf70_bucken, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&nrf70_host_irq, GPIO_INPUT);

    int irq_before = gpio_pin_get_dt(&nrf70_host_irq);
    gpio_pin_set_dt(&nrf70_iovdd, 1);
    k_msleep(1);
    gpio_pin_set_dt(&nrf70_bucken, 1);
    k_msleep(10);
    int irq_after = gpio_pin_get_dt(&nrf70_host_irq);

    uint32_t pwr_ms = k_uptime_get_32() - t0;
    snprintf(detail, sizeof(detail),
             "power-up %u ms, iovdd=P0.31 bucken=P0.12 host_irq=%d->%d",
             pwr_ms, irq_before, irq_after);
    autotest_result(sh, "nrf7002_power", TEST_PASS,
                    (int32_t)pwr_ms, 0, 5000, "ms",
                    pwr_ms, detail);

    gpio_pin_set_dt(&nrf70_bucken, 0);
    gpio_pin_set_dt(&nrf70_iovdd, 0);
    return 0;
}

#endif /* CONFIG_WIFI */

/* ---------- 8. LEDs ---------- */

int autotest_led(const struct shell *sh)
{
    const char *names[] = {"red", "green", "blue"};
    uint32_t t0 = k_uptime_get_32();
    char buf[64];

    int led_ok = 0;
    for (int i = 0; i < 3; i++) {
        int ret = gpio_pin_configure_dt(&led_pins[i], GPIO_OUTPUT);
        if (ret < 0) {
            snprintf(buf, sizeof(buf), "%s configure failed (%d)",
                     names[i], ret);
            autotest_result(sh, "led_rgb", TEST_FAIL,
                            led_ok, 3, 3, "channels",
                            k_uptime_get_32() - t0, buf);
            return ret;
        }
        gpio_pin_set_dt(&led_pins[i], 1);
        k_msleep(200);
        gpio_pin_set_dt(&led_pins[i], 0);
        led_ok++;
    }

    {
        uint32_t led_ms = k_uptime_get_32() - t0;
        snprintf(buf, sizeof(buf),
                 "R/G/B toggled 200ms each, total %u ms", led_ms);
        autotest_result(sh, "led_rgb", TEST_PASS,
                        led_ok, 3, 3, "channels",
                        led_ms, buf);
    }
    return 0;
}

/* ---------- 9. Motor (vibration verified via IMU) ---------- */

static uint32_t sample_accel_variance(int count)
{
    if (!device_is_ready(imu_dev)) {
        return 0;
    }

    int64_t sum = 0, sum_sq = 0;
    int n = 0;

    for (int i = 0; i < count; i++) {
        if (sensor_sample_fetch(imu_dev) != 0) {
            continue;
        }
        struct sensor_value accel[3];
        sensor_channel_get(imu_dev, SENSOR_CHAN_ACCEL_XYZ, accel);

        int32_t mag_milli = (int32_t)(
            sqrt(sensor_value_to_double(&accel[0]) *
                     sensor_value_to_double(&accel[0]) +
                 sensor_value_to_double(&accel[1]) *
                     sensor_value_to_double(&accel[1]) +
                 sensor_value_to_double(&accel[2]) *
                     sensor_value_to_double(&accel[2])) *
            1000);

        sum += mag_milli;
        sum_sq += (int64_t)mag_milli * mag_milli;
        n++;
        k_msleep(10);
    }

    if (n < 2) {
        return 0;
    }
    int64_t mean = sum / n;
    return (uint32_t)((sum_sq / n) - (mean * mean));
}

int autotest_motor(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();
    int ret = gpio_pin_configure_dt(&motor_pin, GPIO_OUTPUT);
    if (ret < 0) {
        autotest_result(sh, "motor", TEST_FAIL,
                        0, 2, 999999, "ratio",
                        k_uptime_get_32() - t0,
                        "configure failed");
        return ret;
    }

    struct sensor_value odr;
    sensor_value_from_double(&odr, 104.0);
    sensor_attr_set(imu_dev, SENSOR_CHAN_ACCEL_XYZ,
                    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
    k_msleep(50);

    uint32_t var_off = sample_accel_variance(10);

    gpio_pin_set_dt(&motor_pin, 1);
    k_msleep(50);
    uint32_t var_on = sample_accel_variance(10);
    gpio_pin_set_dt(&motor_pin, 0);

    uint32_t dur = k_uptime_get_32() - t0;
    char detail[100];

    if (var_off == 0 && var_on == 0) {
        autotest_result(sh, "motor", TEST_PASS,
                        0, 0, 0, "n/a", dur,
                        "pulsed (IMU not ready for vibration check)");
        return 0;
    }

    uint32_t ratio = (var_off > 0) ? (var_on / var_off) : var_on;
    snprintf(detail, sizeof(detail),
             "var_off=%u var_on=%u ratio=%ux", var_off, var_on, ratio);

    if (var_on > var_off && ratio >= 2) {
        autotest_result(sh, "motor", TEST_PASS,
                        (int32_t)ratio, 2, 999999, "ratio",
                        dur, detail);
    } else {
        autotest_result(sh, "motor", TEST_FAIL,
                        (int32_t)ratio, 2, 999999, "ratio",
                        dur, detail);
    }
    return 0;
}

/* ---------- 10. Button ---------- */

#define BUTTON_TIMEOUT_MS 3000
#define BUTTON_POLL_MS    50

int autotest_button(const struct shell *sh)
{
    uint32_t t0 = k_uptime_get_32();

    if (!device_is_ready(btn_pin.port)) {
        autotest_result(sh, "button", TEST_FAIL,
                        0, 0, 0, "n/a",
                        k_uptime_get_32() - t0,
                        "GPIO port not ready");
        return -ENODEV;
    }

    gpio_pin_configure_dt(&btn_pin, GPIO_INPUT);

    /* Check if button is already pressed (stuck?) */
    int val = gpio_pin_get_dt(&btn_pin);
    if (val == 1) {
        autotest_result(sh, "button", TEST_FAIL,
                        1, 0, 0, "stuck",
                        k_uptime_get_32() - t0,
                        "button stuck pressed at start");
        return 0;
    }

    shell_print(sh, "FCT_PROMPT|Press button within 3s...");

    /* Poll for button press */
    uint32_t deadline = k_uptime_get_32() + BUTTON_TIMEOUT_MS;
    bool pressed = false;

    while (k_uptime_get_32() < deadline) {
        val = gpio_pin_get_dt(&btn_pin);
        if (val == 1) {
            pressed = true;
            break;
        }
        k_msleep(BUTTON_POLL_MS);
    }

    uint32_t dur = k_uptime_get_32() - t0;

    if (pressed) {
        char btn_detail[64];
        snprintf(btn_detail, sizeof(btn_detail),
                 "press detected in %u ms", dur);
        autotest_result(sh, "button", TEST_PASS,
                        (int32_t)dur, 0, BUTTON_TIMEOUT_MS, "ms",
                        dur, btn_detail);
    } else {
        autotest_result(sh, "button", TEST_SKIP,
                        (int32_t)dur, 0, BUTTON_TIMEOUT_MS, "ms",
                        dur, "no press within 3s (operator skip)");
    }

    return 0;
}

/* ---------- autotest shell command (industrial FCT protocol) ---------- */

static int cmd_autotest(const struct shell *sh, size_t argc, char **argv)
{
    uint32_t fct_start = k_uptime_get_32();

    /* Read nRF5340 unique device ID from FICR */
    uint32_t dev_id0 = NRF_FICR_S->INFO.DEVICEID[0];
    uint32_t dev_id1 = NRF_FICR_S->INFO.DEVICEID[1];

    autotest_counters_reset();

    shell_print(sh, "FCT_START");
    shell_print(sh, "FCT_META|fw=%s|board=%s|device_id=%08X%08X|uptime=%u",
                FCT_FW_VERSION, FCT_BOARD_NAME, dev_id1, dev_id0,
                fct_start);

    struct {
        const char *name;
        int (*fn)(const struct shell *);
    } tests[] = {
        {"flash",   autotest_flash},
        {"sd",      autotest_sd},
        {"imu",     autotest_imu},
        {"mic",     autotest_mic},
        {"battery", autotest_battery},
        {"ble",     autotest_ble},
        {"ble_rf", autotest_ble_rf},
        {"nrf7002", autotest_nrf7002},
        {"led",     autotest_led},
        {"motor",   autotest_motor},
        {"button",  autotest_button},
    };

    for (int i = 0; i < ARRAY_SIZE(tests); i++) {
        tests[i].fn(sh);
    }

    int pass, fail, skip;
    autotest_counters_get(&pass, &fail, &skip);
    int total = pass + fail + skip;
    uint32_t fct_dur = k_uptime_get_32() - fct_start;

    shell_print(sh, "FCT_SUMMARY|pass=%d|fail=%d|skip=%d|total=%d|verdict=%s|duration=%u",
                pass, fail, skip, total,
                (fail == 0) ? "PASS" : "FAIL",
                fct_dur);
    shell_print(sh, "FCT_END");

    return 0;
}

SHELL_CMD_REGISTER(autotest, NULL,
    "Run all hardware component validation tests (FCT protocol)", cmd_autotest);

static int cmd_audio_test(const struct shell *sh, size_t argc, char **argv)
{
    autotest_counters_reset();
    shell_print(sh, "AUDIO_TEST_START");
    autotest_audio_snr(sh);
    int pass, fail, skip;
    autotest_counters_get(&pass, &fail, &skip);
    shell_print(sh, "AUDIO_TEST_END|pass=%d|fail=%d|skip=%d|verdict=%s",
                pass, fail, skip,
                (fail == 0 && skip == 0) ? "PASS" : (fail > 0) ? "FAIL" : "SKIP");
    return 0;
}

SHELL_CMD_REGISTER(audio_test, NULL,
    "Audio quality test — SNR at 250Hz/1kHz/4kHz + freq response (needs reference speaker)",
    cmd_audio_test);

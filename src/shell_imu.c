/*
 * Interactive shell commands for IMU (LSM6DS3TR-C).
 */
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "bom.h"

static const struct device *const imu =
    DEVICE_DT_GET(DT_NODELABEL(lsm6ds3tr_c));
static const struct gpio_dt_spec imu_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(lsm6dsl_en_pin), enable_gpios, {0});

static int cmd_imu_whoami(const struct shell *sh, size_t argc, char **argv)
{
    const struct device *i2c =
        DEVICE_DT_GET(DT_BUS(DT_NODELABEL(lsm6ds3tr_c)));
    if (!device_is_ready(i2c)) {
        shell_error(sh, "I2C bus not ready");
        return -ENODEV;
    }

    uint8_t val = 0;
    int ret = i2c_reg_read_byte(i2c, BOM_IMU_I2C_ADDR,
                                BOM_IMU_WHOAMI_REG, &val);
    if (ret) {
        shell_error(sh, "I2C read failed (%d)", ret);
        return ret;
    }

    shell_print(sh, "WHO_AM_I: 0x%02X (expected 0x%02X) %s",
                val, BOM_IMU_WHOAMI_VAL,
                val == BOM_IMU_WHOAMI_VAL ? "OK" : "MISMATCH");
    return 0;
}

static int cmd_imu_get(const struct shell *sh, size_t argc, char **argv)
{
    if (!device_is_ready(imu)) {
        shell_error(sh, "Device not ready");
        return -ENODEV;
    }

    struct sensor_value odr;
    sensor_value_from_double(&odr, 12.5);
    sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ,
                    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
    sensor_attr_set(imu, SENSOR_CHAN_GYRO_XYZ,
                    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);

    int ret = sensor_sample_fetch(imu);
    if (ret) {
        shell_error(sh, "Fetch failed (%d)", ret);
        return ret;
    }

    struct sensor_value accel[3], gyro[3];
    sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel);
    sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyro);

    shell_print(sh, "accel: %d.%06d  %d.%06d  %d.%06d",
                accel[0].val1, accel[0].val2,
                accel[1].val1, accel[1].val2,
                accel[2].val1, accel[2].val2);
    shell_print(sh, "gyro:  %d.%06d  %d.%06d  %d.%06d",
                gyro[0].val1, gyro[0].val2,
                gyro[1].val1, gyro[1].val2,
                gyro[2].val1, gyro[2].val2);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_imu,
    SHELL_CMD(whoami, NULL, "Read WHO_AM_I register", cmd_imu_whoami),
    SHELL_CMD(get, NULL, "Read accel + gyro", cmd_imu_get),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(imu, &sub_imu, "IMU commands", NULL);

static int imu_poweron(void)
{
    if (!device_is_ready(imu_en.port)) {
        return -ENODEV;
    }
    gpio_pin_configure_dt(&imu_en, (GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1));
    gpio_pin_set_dt(&imu_en, 1);
    k_msleep(50);
    return 0;
}
SYS_INIT(imu_poweron, POST_KERNEL, 89);

/*
 * Interactive shell commands for SPI NOR flash.
 * Reused from omi/firmware/test/src/spi_flash.c with minimal changes.
 */
#include <stdlib.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/shell/shell.h>

static const struct device *const flash = DEVICE_DT_GET(DT_NODELABEL(spi_flash));
static const struct gpio_dt_spec flash_mosi =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(flash_mosi_pin), gpios, {0});
static bool flash_shell_init;

static int cmd_flash_id(const struct shell *sh, size_t argc, char **argv)
{
    uint8_t id[3];

    gpio_pin_configure_dt(&flash_mosi, GPIO_OUTPUT);
    gpio_pin_set_dt(&flash_mosi, 1);
    pm_device_action_run(flash, PM_DEVICE_ACTION_RESUME);

    int ret = flash_read_jedec_id(flash, id);
    if (ret < 0) {
        shell_error(sh, "Failed to read flash ID (%d)", ret);
    } else {
        shell_print(sh, "Flash ID: %02x %02x %02x", id[0], id[1], id[2]);
    }

    pm_device_action_run(flash, PM_DEVICE_ACTION_SUSPEND);
    return ret;
}

static int cmd_flash_read(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 3) {
        shell_error(sh, "Usage: flash read <addr> <len>");
        return -EINVAL;
    }

    uint32_t addr = strtoul(argv[1], NULL, 0);
    size_t len = strtoul(argv[2], NULL, 0);

    gpio_pin_configure_dt(&flash_mosi, GPIO_OUTPUT);
    gpio_pin_set_dt(&flash_mosi, 1);
    pm_device_action_run(flash, PM_DEVICE_ACTION_RESUME);

    uint8_t buf[16];
    while (len > 0) {
        size_t rd = MIN(len, sizeof(buf));
        int ret = flash_read(flash, addr, buf, rd);
        if (ret < 0) {
            shell_error(sh, "Read failed at 0x%08x (%d)", addr, ret);
            break;
        }
        shell_hexdump_line(sh, addr, buf, rd);
        addr += rd;
        len -= rd;
    }

    pm_device_action_run(flash, PM_DEVICE_ACTION_SUSPEND);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_flash,
    SHELL_CMD(id, NULL, "Read JEDEC ID", cmd_flash_id),
    SHELL_CMD_ARG(read, NULL, "Read: flash read <addr> <len>", cmd_flash_read, 3, 0),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(flash, &sub_flash, "SPI NOR flash commands", NULL);

static int flash_shell_setup(void)
{
    pm_device_action_run(flash, PM_DEVICE_ACTION_SUSPEND);
    flash_shell_init = true;
    return 0;
}
SYS_INIT(flash_shell_setup, APPLICATION, 91);

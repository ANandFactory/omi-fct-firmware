/*
 * System commands: power off, version info.
 */
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/poweroff.h>

static int cmd_sys_off(const struct shell *sh, size_t argc, char **argv)
{
    shell_print(sh, "Powering off...");
    k_msleep(100);
    sys_poweroff();
    return 0;
}

static int cmd_sys_info(const struct shell *sh, size_t argc, char **argv)
{
    shell_print(sh, "Omi CV1 Manufacturing Test Firmware");
    shell_print(sh, "Board: " CONFIG_BOARD);
    shell_print(sh, "BT name: " CONFIG_BT_DEVICE_NAME);
    shell_print(sh, "FW rev: " CONFIG_BT_DIS_FW_REV_STR);
    shell_print(sh, "HW rev: " CONFIG_BT_DIS_HW_REV_STR);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_sys,
    SHELL_CMD(off, NULL, "Power off device", cmd_sys_off),
    SHELL_CMD(info, NULL, "Show firmware info", cmd_sys_info),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(sys, &sub_sys, "System commands", NULL);

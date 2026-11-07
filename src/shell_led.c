/*
 * Interactive shell commands for RGB LEDs.
 */
#include <stdlib.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

static const struct gpio_dt_spec leds[] = {
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(led_red), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(led_green), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(led_blue), gpios, {0}),
};

static int led_set(int num, int state)
{
    if (num < 0 || num > 2) return -EINVAL;
    gpio_pin_configure_dt(&leds[num], GPIO_OUTPUT);
    return gpio_pin_set_dt(&leds[num], state);
}

static int cmd_led_on(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 2) { shell_error(sh, "Usage: led on <0|1|2>"); return -EINVAL; }
    return led_set(atoi(argv[1]), 1);
}

static int cmd_led_off(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 2) { shell_error(sh, "Usage: led off <0|1|2>"); return -EINVAL; }
    return led_set(atoi(argv[1]), 0);
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_led,
    SHELL_CMD_ARG(on, NULL, "LED on: 0=red 1=green 2=blue", cmd_led_on, 2, 0),
    SHELL_CMD_ARG(off, NULL, "LED off: 0=red 1=green 2=blue", cmd_led_off, 2, 0),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(led, &sub_led, "LED commands", NULL);

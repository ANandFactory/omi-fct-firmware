/*
 * Interactive shell commands for haptic motor.
 */
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

static const struct gpio_dt_spec motor =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(motor_pin), gpios, {0});

static struct k_work_delayable motor_off_work;

static void motor_off_handler(struct k_work *work)
{
    gpio_pin_set_dt(&motor, 0);
}

static int cmd_motor_on(const struct shell *sh, size_t argc, char **argv)
{
    gpio_pin_configure_dt(&motor, GPIO_OUTPUT);
    gpio_pin_set_dt(&motor, 1);
    k_work_schedule(&motor_off_work, K_MSEC(100));
    shell_print(sh, "motor on");
    return 0;
}

static int cmd_motor_off(const struct shell *sh, size_t argc, char **argv)
{
    k_work_cancel_delayable(&motor_off_work);
    gpio_pin_configure_dt(&motor, GPIO_OUTPUT);
    gpio_pin_set_dt(&motor, 0);
    shell_print(sh, "motor off");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_motor,
    SHELL_CMD(on, NULL, "Motor on (auto-off 100ms)", cmd_motor_on),
    SHELL_CMD(off, NULL, "Motor off", cmd_motor_off),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(motor, &sub_motor, "Motor commands", NULL);

static int motor_init(void)
{
    k_work_init_delayable(&motor_off_work, motor_off_handler);
    return 0;
}
SYS_INIT(motor_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

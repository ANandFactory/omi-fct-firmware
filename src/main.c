#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/shell/shell.h>

#include "autotest.h"

static const struct device *const buttons = DEVICE_DT_GET(DT_ALIAS(buttons));
static const struct gpio_dt_spec rfsw_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(rfsw_en_pin), gpios, {0});

K_MSGQ_DEFINE(input_button, sizeof(struct input_event), 4, 4);

static void input_cb(struct input_event *evt, void *user_data)
{
    k_msgq_put(&input_button, evt, K_NO_WAIT);
}
INPUT_CALLBACK_DEFINE(NULL, input_cb, NULL);

int main(void)
{
    int ret;

    /* RF switch on — required for BLE antenna path */
    gpio_pin_configure_dt(&rfsw_en, (GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1));
    gpio_pin_set_dt(&rfsw_en, 1);

    printk("\n=== Omi CV1 Manufacturing Test Firmware ===\n");
    printk("Type 'autotest' to run all component checks\n");
    printk("Type 'help' to see individual commands\n\n");

    /* Button handler — press = motor + LED feedback (manual verification) */
    ret = pm_device_runtime_get(buttons);
    if (ret < 0) {
        printk("Button device init failed (%d)\n", ret);
    }

    k_msgq_purge(&input_button);

    struct input_event evt;
    while (1) {
        ret = k_msgq_get(&input_button, &evt, K_FOREVER);
        if (ret != 0) {
            continue;
        }

        if (evt.code == INPUT_KEY_ENTER) {
            if (evt.value == 1) {
                shell_execute_cmd(NULL, "motor on");
                shell_execute_cmd(NULL, "led on 0");
                shell_execute_cmd(NULL, "led on 2");
            } else {
                shell_execute_cmd(NULL, "motor off");
                shell_execute_cmd(NULL, "led off 0");
                shell_execute_cmd(NULL, "led off 2");
            }
        }
    }

    return 0;
}

/*
 * Interactive shell commands for battery / charging.
 */
#include <hal/nrf_saadc.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

static const struct device *const adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc));
static const struct gpio_dt_spec bat_read =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bat_read_pin), gpios, {0});
static const struct gpio_dt_spec bat_chg =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bat_chg_pin), gpios, {0});

static int cmd_bat_get(const struct shell *sh, size_t argc, char **argv)
{
    gpio_pin_configure_dt(&bat_read, GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1);
    gpio_pin_set(bat_read.port, bat_read.pin, 0);

    struct adc_channel_cfg ch = {
        .gain = ADC_GAIN_1_3,
        .reference = ADC_REF_INTERNAL,
        .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 10),
        .channel_id = 0,
#if defined(CONFIG_ADC_CONFIGURABLE_INPUTS)
        .input_positive = NRF_SAADC_INPUT_AIN0,
#endif
    };
    int ret = adc_channel_setup(adc_dev, &ch);
    if (ret) {
        shell_error(sh, "ADC setup failed (%d)", ret);
        gpio_pin_configure_dt(&bat_read, GPIO_INPUT);
        return ret;
    }

    NRF_SAADC_S->TASKS_CALIBRATEOFFSET = 1;

    uint16_t buf[2];
    struct adc_sequence_options opts = { .extra_samplings = 1 };
    struct adc_sequence seq = {
        .options = &opts,
        .channels = BIT(0),
        .buffer = buf,
        .buffer_size = sizeof(buf),
        .resolution = 10,
    };

    ret = adc_read(adc_dev, &seq);
    gpio_pin_configure_dt(&bat_read, GPIO_INPUT);
    if (ret) {
        shell_error(sh, "ADC read failed (%d)", ret);
        return ret;
    }

    shell_print(sh, "ADC raw: %d", buf[1]);
    shell_print(sh, "Voltage: %.3f V", (buf[1] * 1.8 * 3) / 1024.0);

    gpio_pin_configure_dt(&bat_chg, GPIO_INPUT | GPIO_PULL_UP);
    shell_print(sh, "Charging: %s",
                gpio_pin_get_dt(&bat_chg) == 0 ? "YES" : "NO");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_bat,
    SHELL_CMD(get, NULL, "Read battery voltage + charge state", cmd_bat_get),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(bat, &sub_bat, "Battery commands", NULL);

/*
 * Shell commands for power profiling modes.
 * Used by power_profile/run.sh + PPK2 to measure current per operating mode.
 *
 * Commands:
 *   power idle      — stop all peripherals, BLE advertising only
 *   power rec-ble   — PDM mic + BLE streaming
 *   power rec-sd    — PDM mic + SD card write
 *   power peak      — all peripherals active
 *   power ble-adv   — BLE advertising (same as idle for now)
 */
#include <zephyr/audio/dmic.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/storage/disk_access.h>

#include "shared_mic_slab.h"

/* Re-use device handles from the DT — same peripherals as autotest */

static const struct device *const dmic_dev =
    DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct gpio_dt_spec mic_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_en_pin), gpios, {0});
static const struct gpio_dt_spec mic_thsel =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_thsel_pin), gpios, {0});
static const struct gpio_dt_spec mic_wake =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_wake_pin), gpios, {0});

static const struct gpio_dt_spec sd_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(sdcard_en_pin), gpios, {0});

static const struct gpio_dt_spec motor_pin =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(motor_pin), gpios, {0});

static const struct gpio_dt_spec led_pins[] = {
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 20, GPIO_ACTIVE_LOW},
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 21, GPIO_ACTIVE_LOW},
    {DEVICE_DT_GET(DT_NODELABEL(gpio0)), 22, GPIO_ACTIVE_LOW},
};

#define MIC_SAMPLE_RATE SHARED_MIC_SAMPLE_RATE
#define MIC_SAMPLE_BITS SHARED_MIC_SAMPLE_BITS
#define MIC_BLOCK_SIZE  SHARED_MIC_BLOCK_SIZE

static bool mic_running;
static bool sd_writing;

static void stop_all(void)
{
    /* Mic off */
    if (mic_running) {
        dmic_trigger(dmic_dev, DMIC_TRIGGER_STOP);
        mic_running = false;
    }
    gpio_pin_set(mic_en.port, mic_en.pin, 0);
    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 0);

    /* SD off */
    if (sd_writing) {
        sd_writing = false;
    }
    gpio_pin_configure_dt(&sd_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&sd_en, 0);

    /* Motor off */
    gpio_pin_configure_dt(&motor_pin, GPIO_OUTPUT);
    gpio_pin_set_dt(&motor_pin, 0);

    /* LEDs off */
    for (int i = 0; i < 3; i++) {
        gpio_pin_configure_dt(&led_pins[i], GPIO_OUTPUT);
        gpio_pin_set_dt(&led_pins[i], 0);
    }
}

static int start_mic(void)
{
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
        .io = { .min_pdm_clk_freq = 512000, .max_pdm_clk_freq = 3500000,
                .min_pdm_clk_dc = 48, .max_pdm_clk_dc = 52 },
        .streams = &stream,
        .channel = { .req_num_streams = 1, .req_num_chan = 2 },
    };
    cfg.channel.req_chan_map_lo =
        dmic_build_channel_map(0, 0, PDM_CHAN_LEFT) |
        dmic_build_channel_map(1, 0, PDM_CHAN_RIGHT);

    int ret = dmic_configure(dmic_dev, &cfg);
    if (ret < 0) return ret;

    ret = dmic_trigger(dmic_dev, DMIC_TRIGGER_START);
    if (ret == 0) mic_running = true;
    return ret;
}

static int cmd_power_idle(const struct shell *sh, size_t argc, char **argv)
{
    stop_all();
    shell_print(sh, "POWER_MODE|idle|all peripherals off");
    return 0;
}

static int cmd_power_ble_adv(const struct shell *sh, size_t argc, char **argv)
{
    stop_all();
    shell_print(sh, "POWER_MODE|ble_adv|BLE advertising only");
    return 0;
}

static int cmd_power_rec_ble(const struct shell *sh, size_t argc, char **argv)
{
    stop_all();
    int ret = start_mic();
    if (ret < 0) {
        shell_error(sh, "Mic start failed (%d)", ret);
        return ret;
    }
    shell_print(sh, "POWER_MODE|rec_ble|PDM mic + BLE active");
    return 0;
}

static int cmd_power_rec_sd(const struct shell *sh, size_t argc, char **argv)
{
    stop_all();

    /* Enable SD card */
    gpio_pin_configure_dt(&sd_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&sd_en, 1);
    k_msleep(50);
    sd_writing = true;

    /* Start mic */
    int ret = start_mic();
    if (ret < 0) {
        shell_error(sh, "Mic start failed (%d)", ret);
        return ret;
    }
    shell_print(sh, "POWER_MODE|rec_sd|PDM mic + SD card active");
    return 0;
}

static int cmd_power_peak(const struct shell *sh, size_t argc, char **argv)
{
    stop_all();

    /* SD on */
    gpio_pin_configure_dt(&sd_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&sd_en, 1);
    sd_writing = true;

    /* Mic on */
    start_mic();

    /* Motor on */
    gpio_pin_configure_dt(&motor_pin, GPIO_OUTPUT);
    gpio_pin_set_dt(&motor_pin, 1);

    /* LEDs on */
    for (int i = 0; i < 3; i++) {
        gpio_pin_configure_dt(&led_pins[i], GPIO_OUTPUT);
        gpio_pin_set_dt(&led_pins[i], 1);
    }

    shell_print(sh, "POWER_MODE|peak|all peripherals active");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_power,
    SHELL_CMD(bleadv,  NULL, "BLE advertising only",           cmd_power_ble_adv),
    SHELL_CMD(idle,    NULL, "All off, BLE advertising only",  cmd_power_idle),
    SHELL_CMD(peak,    NULL, "All peripherals active",         cmd_power_peak),
    SHELL_CMD(recble,  NULL, "PDM mic + BLE streaming",        cmd_power_rec_ble),
    SHELL_CMD(recsd,   NULL, "PDM mic + SD card write",        cmd_power_rec_sd),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(power, &sub_power, "Power profiling mode control", NULL);

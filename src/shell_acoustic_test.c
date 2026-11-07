/*
 * Acoustic test commands for manufacturing — runs from FCT firmware.
 * Reuses mic primitives (Goertzel, RMS, noise floor) with RESULT| output.
 */
#include <math.h>
#include <stdio.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "shared_mic_slab.h"

#define SAMPLE_RATE SHARED_MIC_SAMPLE_RATE
#define SAMPLE_BITS SHARED_MIC_SAMPLE_BITS
#define CAPTURE_MS  SHARED_MIC_CAPTURE_MS
#define BLOCK_SIZE  SHARED_MIC_BLOCK_SIZE

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const struct device *const acst_dmic = DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct gpio_dt_spec acst_mic_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_en_pin), gpios, {0});
static const struct gpio_dt_spec acst_mic_thsel =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_thsel_pin), gpios, {0});
static const struct gpio_dt_spec acst_mic_wake =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_wake_pin), gpios, {0});


static void acst_mic_on(void)
{
    gpio_pin_configure_dt(&acst_mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&acst_mic_thsel, 1);
    gpio_pin_configure_dt(&acst_mic_wake, GPIO_INPUT);
    gpio_pin_configure_dt(&acst_mic_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&acst_mic_en, 1);
}

static void acst_mic_off(void)
{
    gpio_pin_set(acst_mic_en.port, acst_mic_en.pin, 0);
    gpio_pin_configure_dt(&acst_mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&acst_mic_thsel, 0);
}

static int acst_configure_dmic(void)
{
    struct pcm_stream_cfg stream = {
        .pcm_rate = SAMPLE_RATE,
        .pcm_width = SAMPLE_BITS,
        .block_size = BLOCK_SIZE,
        .mem_slab = &shared_mic_slab,
    };
    struct dmic_cfg cfg = {
        .io = { .min_pdm_clk_freq = 512000, .max_pdm_clk_freq = 3500000,
                .min_pdm_clk_dc = 48, .max_pdm_clk_dc = 52 },
        .streams = &stream,
        .channel = { .req_num_streams = 1, .req_num_chan = 1 },
    };
    cfg.channel.req_chan_map_lo =
        dmic_build_channel_map(0, 0, PDM_CHAN_LEFT);
    return dmic_configure(acst_dmic, &cfg);
}

static void acst_discard_warmup(void)
{
    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        int ret = dmic_read(acst_dmic, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&shared_mic_slab, discard);
        }
    }
}

static double acst_goertzel(const int16_t *samples, int n,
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

static uint32_t acst_rms(const int16_t *samples, int n)
{
    int64_t sum_sq = 0;
    for (int i = 0; i < n; i++) {
        int32_t s = samples[i];
        sum_sq += s * s;
    }
    return (uint32_t)sqrt((double)sum_sq / n);
}

/* ---- Test: noise floor ---- */
static int acst_test_noisefloor(const struct shell *sh)
{
    int64_t start = k_uptime_get();

    acst_mic_on();
    k_msleep(100);

    int ret = acst_configure_dmic();
    if (ret < 0) {
        acst_mic_off();
        shell_print(sh, "RESULT|acst_noisefloor|F|0|0|500|rms|%lld|dmic_cfg=%d",
                    k_uptime_get() - start, ret);
        return -1;
    }

    dmic_trigger(acst_dmic, DMIC_TRIGGER_START);
    acst_discard_warmup();

    uint64_t total_sq = 0;
    int total_n = 0;
    double max_hum = 0;

    for (int i = 0; i < 4; i++) {
        void *buf = NULL;
        uint32_t size = 0;
        ret = dmic_read(acst_dmic, 0, &buf, &size, 2000);
        if (ret < 0 || !buf) break;
        int16_t *samples = (int16_t *)buf;
        int n = size / sizeof(int16_t);
        for (int j = 0; j < n; j++) {
            int32_t s = samples[j];
            total_sq += s * s;
        }
        total_n += n;
        double mag_50 = acst_goertzel(samples, n, 50, SAMPLE_RATE);
        double mag_60 = acst_goertzel(samples, n, 60, SAMPLE_RATE);
        double hum = (mag_50 > mag_60) ? mag_50 : mag_60;
        if (hum > max_hum) max_hum = hum;
        k_mem_slab_free(&shared_mic_slab, buf);
    }

    dmic_trigger(acst_dmic, DMIC_TRIGGER_STOP);
    acst_mic_off();
    int64_t dur = k_uptime_get() - start;

    if (total_n == 0) {
        shell_print(sh, "RESULT|acst_noisefloor|F|0|0|500|rms|%lld|no_samples", dur);
        return -1;
    }

    uint32_t rms = (uint32_t)sqrt((double)total_sq / total_n);
    const char *v = (rms < 2000) ? "P" : "F";
    shell_print(sh, "RESULT|acst_noisefloor|%s|%u|0|2000|rms|%lld|hum=%u",
                v, rms, dur, (uint32_t)max_hum);
    return (rms < 2000) ? 0 : -1;
}

/* ---- Test: microphone RMS (checks mic is alive) ---- */
static int acst_test_mic_rms(const struct shell *sh)
{
    int64_t start = k_uptime_get();

    acst_mic_on();
    k_msleep(100);

    int ret = acst_configure_dmic();
    if (ret < 0) {
        acst_mic_off();
        shell_print(sh, "RESULT|acst_mic_rms|F|0|10|32768|rms|%lld|dmic_cfg=%d",
                    k_uptime_get() - start, ret);
        return -1;
    }

    dmic_trigger(acst_dmic, DMIC_TRIGGER_START);
    acst_discard_warmup();

    void *buf = NULL;
    uint32_t size = 0;
    ret = dmic_read(acst_dmic, 0, &buf, &size, 2000);
    dmic_trigger(acst_dmic, DMIC_TRIGGER_STOP);
    acst_mic_off();
    int64_t dur = k_uptime_get() - start;

    if (ret < 0 || !buf || size == 0) {
        shell_print(sh, "RESULT|acst_mic_rms|F|0|10|32768|rms|%lld|read_fail=%d",
                    dur, ret);
        return -1;
    }

    int16_t *samples = (int16_t *)buf;
    int n = size / sizeof(int16_t);
    uint32_t rms = acst_rms(samples, n);
    k_mem_slab_free(&shared_mic_slab, buf);

    const char *v = (rms >= 10) ? "P" : "F";
    shell_print(sh, "RESULT|acst_mic_rms|%s|%u|10|32768|rms|%lld|samples=%d",
                v, rms, dur, n);
    return (rms >= 10) ? 0 : -1;
}

/* ---- Test: 1kHz tone detection (host plays tone, device listens) ---- */
static int acst_test_tone(const struct shell *sh, int freq)
{
    int64_t start = k_uptime_get();

    acst_mic_on();
    k_msleep(100);

    int ret = acst_configure_dmic();
    if (ret < 0) {
        acst_mic_off();
        shell_print(sh, "RESULT|acst_tone_%d|F|0|3|100|dB|%lld|dmic_cfg=%d",
                    freq, k_uptime_get() - start, ret);
        return -1;
    }

    dmic_trigger(acst_dmic, DMIC_TRIGGER_START);
    acst_discard_warmup();

    void *buf = NULL;
    uint32_t size = 0;
    ret = dmic_read(acst_dmic, 0, &buf, &size, 2000);
    dmic_trigger(acst_dmic, DMIC_TRIGGER_STOP);
    acst_mic_off();
    int64_t dur = k_uptime_get() - start;

    if (ret < 0 || !buf || size == 0) {
        shell_print(sh, "RESULT|acst_tone_%d|F|0|3|100|dB|%lld|read_fail",
                    freq, dur);
        return -1;
    }

    int16_t *samples = (int16_t *)buf;
    int n = size / sizeof(int16_t);

    double signal_amp = acst_goertzel(samples, n, freq, SAMPLE_RATE);
    uint32_t total_rms = acst_rms(samples, n);

    double signal_rms = signal_amp / 1.414;
    double noise_rms_sq = (double)total_rms * total_rms - signal_rms * signal_rms;
    double noise_rms = (noise_rms_sq > 0) ? sqrt(noise_rms_sq) : 1.0;
    int snr_db = (noise_rms > 0) ?
        (int)(20.0 * log10(signal_rms / noise_rms)) : 0;

    k_mem_slab_free(&shared_mic_slab, buf);

    const char *v = (snr_db >= 3) ? "P" : "F";
    shell_print(sh, "RESULT|acst_tone_%d|%s|%d|3|100|dB|%lld|mag=%u_rms=%u",
                freq, v, snr_db, dur, (uint32_t)signal_amp, total_rms);
    return (snr_db >= 3) ? 0 : -1;
}

/* ---- Shell command: acoustic_test [all|noisefloor|rms|tone] ---- */
static int cmd_acoustic_test(const struct shell *sh, size_t argc, char **argv)
{
    if (!device_is_ready(acst_dmic)) {
        shell_print(sh, "RESULT|acst_dmic|F|0|||bool|0|pdm_not_ready");
        return -1;
    }

    const char *mode = (argc > 1) ? argv[1] : "all";
    bool run_nf = (strcmp(mode, "all") == 0 || strcmp(mode, "noisefloor") == 0);
    bool run_rms = (strcmp(mode, "all") == 0 || strcmp(mode, "rms") == 0);
    bool run_tone = (strcmp(mode, "all") == 0 || strcmp(mode, "tone") == 0);

    int pass = 0, fail = 0;
    int64_t total_start = k_uptime_get();

    shell_print(sh, "ACOUSTIC_TEST_START");

    if (run_nf) {
        if (acst_test_noisefloor(sh) == 0) pass++; else fail++;
    }
    if (run_rms) {
        if (acst_test_mic_rms(sh) == 0) pass++; else fail++;
    }
    if (run_tone) {
        if (acst_test_tone(sh, 1000) == 0) pass++; else fail++;
    }

    int64_t total_dur = k_uptime_get() - total_start;
    shell_print(sh, "ACOUSTIC_TEST_END|%dP|%dF|%lldms", pass, fail, total_dur);
    return fail > 0 ? 1 : 0;
}

SHELL_CMD_REGISTER(acoustic_test, NULL,
                   "Acoustic validation [all|noisefloor|rms|tone]",
                   cmd_acoustic_test);

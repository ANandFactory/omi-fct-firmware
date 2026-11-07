/*
 * Interactive shell commands for microphone (T5838 PDM).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "bom.h"
#include "shared_mic_slab.h"

#define SAMPLE_RATE SHARED_MIC_SAMPLE_RATE
#define SAMPLE_BITS SHARED_MIC_SAMPLE_BITS
#define CAPTURE_MS  SHARED_MIC_CAPTURE_MS
#define BLOCK_SIZE  SHARED_MIC_BLOCK_SIZE

static const struct device *const dmic = DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct gpio_dt_spec mic_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_en_pin), gpios, {0});
static const struct gpio_dt_spec mic_thsel =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_thsel_pin), gpios, {0});
static const struct gpio_dt_spec mic_wake =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_wake_pin), gpios, {0});


static void mic_on(void)
{
    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 1);
    gpio_pin_configure_dt(&mic_wake, GPIO_INPUT);
    gpio_pin_configure_dt(&mic_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_en, 1);
}

static void mic_off(void)
{
    gpio_pin_set(mic_en.port, mic_en.pin, 0);
    gpio_pin_configure_dt(&mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&mic_thsel, 0);
}

static int cmd_mic_capture(const struct shell *sh, size_t argc, char **argv)
{
    if (!device_is_ready(dmic)) {
        shell_error(sh, "PDM not ready");
        return -ENODEV;
    }

    int seconds = (argc > 1) ? atoi(argv[1]) : 1;
    if (seconds <= 0) seconds = 1;
    int blocks = seconds * (1000 / CAPTURE_MS);

    mic_on();
    k_msleep(100);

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

    int ret = dmic_configure(dmic, &cfg);
    if (ret < 0) {
        shell_error(sh, "Configure failed (%d)", ret);
        mic_off();
        return ret;
    }

    dmic_trigger(dmic, DMIC_TRIGGER_START);

    /* Discard warm-up blocks — PDM decimation filter needs ~1s to settle.
     * Without this, first samples have transients that corrupt FFT analysis. */
    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(dmic, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&shared_mic_slab, discard);
        }
    }

    shell_print(sh, "S");
    for (int i = 0; i < blocks; i++) {
        void *buf = NULL;
        uint32_t size = 0;
        ret = dmic_read(dmic, 0, &buf, &size, 2000);
        if (ret < 0 || !buf) {
            shell_error(sh, "Read failed (%d)", ret);
            break;
        }
        int16_t *samples = (int16_t *)buf;
        for (int j = 0; j < (int)(size / sizeof(int16_t)); j++) {
            shell_print(sh, "%d", samples[j]);
        }
        k_mem_slab_free(&shared_mic_slab, buf);
    }
    dmic_trigger(dmic, DMIC_TRIGGER_STOP);
    shell_print(sh, "E");
    mic_off();
    return 0;
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double mic_goertzel(const int16_t *samples, int n,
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

static uint32_t mic_rms(const int16_t *samples, int n)
{
    int64_t sum_sq = 0;
    for (int i = 0; i < n; i++) {
        int32_t s = samples[i];
        sum_sq += s * s;
    }
    return (uint32_t)sqrt((double)sum_sq / n);
}

static int cmd_mic_tone(const struct shell *sh, size_t argc, char **argv)
{
    if (argc < 2) {
        shell_error(sh, "Usage: mic tone <freq_hz>");
        return -EINVAL;
    }

    int target_freq = atoi(argv[1]);
    if (target_freq < 100 || target_freq > 7000) {
        shell_error(sh, "Frequency must be 100-7000 Hz (Nyquist: 8000)");
        return -EINVAL;
    }

    if (!device_is_ready(dmic)) {
        shell_error(sh, "PDM not ready");
        return -ENODEV;
    }

    mic_on();
    k_msleep(10);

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

    int ret = dmic_configure(dmic, &cfg);
    if (ret < 0) {
        shell_error(sh, "Configure failed (%d)", ret);
        mic_off();
        return ret;
    }

    dmic_trigger(dmic, DMIC_TRIGGER_START);

    /* Discard warm-up blocks (PDM decimation filter settling) */
    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(dmic, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&shared_mic_slab, discard);
        }
    }

    void *buffer = NULL;
    uint32_t size = 0;
    ret = dmic_read(dmic, 0, &buffer, &size, 2000);
    dmic_trigger(dmic, DMIC_TRIGGER_STOP);
    mic_off();

    if (ret < 0 || buffer == NULL || size == 0) {
        shell_print(sh, "RESULT:mic_tone:FAIL:dmic_read failed");
        return -EIO;
    }

    int16_t *samples = (int16_t *)buffer;
    int n = size / sizeof(int16_t);

    double signal_amp = mic_goertzel(samples, n, target_freq, SAMPLE_RATE);
    uint32_t total_rms = mic_rms(samples, n);

    double signal_rms = signal_amp / 1.414;
    double noise_rms_sq = (double)total_rms * total_rms - signal_rms * signal_rms;
    double noise_rms = (noise_rms_sq > 0) ? sqrt(noise_rms_sq) : 1.0;
    int snr_db = (noise_rms > 0) ?
        (int)(20.0 * log10(signal_rms / noise_rms)) : 0;

    k_mem_slab_free(&shared_mic_slab, buffer);

    char detail[120];
    snprintf(detail, sizeof(detail),
             "freq=%d mag=%u rms=%u snr=%ddB (min %ddB)",
             target_freq, (uint32_t)signal_amp, total_rms, snr_db,
             BOM_MIC_TONE_SNR_MIN);

    if (snr_db >= BOM_MIC_TONE_SNR_MIN) {
        shell_print(sh, "RESULT:mic_tone:PASS:%s", detail);
    } else {
        shell_print(sh, "RESULT:mic_tone:FAIL:%s", detail);
    }

    return 0;
}

static int cmd_mic_capture_bin(const struct shell *sh, size_t argc, char **argv)
{
    if (!device_is_ready(dmic)) {
        shell_error(sh, "PDM not ready");
        return -ENODEV;
    }

    int seconds = (argc > 1) ? atoi(argv[1]) : 1;
    if (seconds <= 0) seconds = 1;
    if (seconds > 30) seconds = 30;
    int blocks = seconds * (1000 / CAPTURE_MS);

    mic_on();
    k_msleep(100);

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

    int ret = dmic_configure(dmic, &cfg);
    if (ret < 0) {
        shell_error(sh, "Configure failed (%d)", ret);
        mic_off();
        return ret;
    }

    dmic_trigger(dmic, DMIC_TRIGGER_START);

    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(dmic, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&shared_mic_slab, discard);
        }
    }

    int total_samples = seconds * SAMPLE_RATE;
    const struct device *uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

    /* At 460800 baud, UART drains ~46 KB/s > 32 KB/s audio.
     * Stream: capture block → send block → free → repeat. */
    int block_samples = BLOCK_SIZE / sizeof(int16_t);
    shell_print(sh, "PCMBIN2|%d|%d|%d|%d", SAMPLE_RATE, SAMPLE_BITS,
                total_samples, block_samples);
    k_msleep(50);

    int sent = 0;
    for (int i = 0; i < blocks && sent < total_samples; i++) {
        void *buf = NULL;
        uint32_t size = 0;
        ret = dmic_read(dmic, 0, &buf, &size, 2000);
        if (ret < 0 || !buf) break;

        int16_t *samples = (int16_t *)buf;
        int n = size / sizeof(int16_t);
        int to_send = (sent + n > total_samples) ? (total_samples - sent) : n;
        int data_bytes = to_send * 2;
        const uint8_t *raw = (const uint8_t *)samples;

        /* CRC first (fast — ~8ms for 16KB at 64MHz) */
        uint16_t crc = 0xFFFF;
        for (int b = 0; b < data_bytes; b++) {
            crc ^= (uint16_t)raw[b] << 8;
            for (int k = 0; k < 8; k++) {
                crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
            }
        }

        /* Sync marker */
        uart_poll_out(uart_dev, 0xAA);
        uart_poll_out(uart_dev, 0x55);

        /* Block length (LE16) */
        uart_poll_out(uart_dev, (uint8_t)(data_bytes & 0xFF));
        uart_poll_out(uart_dev, (uint8_t)((data_bytes >> 8) & 0xFF));

        /* PCM data (tight loop — no CRC overhead per byte) */
        for (int b = 0; b < data_bytes; b++) {
            uart_poll_out(uart_dev, raw[b]);
        }

        /* CRC16 footer (LE) */
        uart_poll_out(uart_dev, (uint8_t)(crc & 0xFF));
        uart_poll_out(uart_dev, (uint8_t)((crc >> 8) & 0xFF));

        sent += to_send;
        k_mem_slab_free(&shared_mic_slab, buf);
    }

    dmic_trigger(dmic, DMIC_TRIGGER_STOP);
    mic_off();

    shell_print(sh, "\nPCMBIN_END|%d", sent);
    return 0;
}

/* Measure ambient noise floor — run before audio quality tests */
static int cmd_mic_noisefloor(const struct shell *sh, size_t argc, char **argv)
{
    if (!device_is_ready(dmic)) {
        shell_error(sh, "PDM not ready");
        return -ENODEV;
    }

    mic_on();
    k_msleep(100);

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

    int ret = dmic_configure(dmic, &cfg);
    if (ret < 0) {
        shell_error(sh, "Configure failed (%d)", ret);
        mic_off();
        return ret;
    }

    dmic_trigger(dmic, DMIC_TRIGGER_START);

    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(dmic, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&shared_mic_slab, discard);
        }
    }

    /* Capture 4 blocks (2s) for stable noise measurement */
    uint64_t total_sq = 0;
    int total_n = 0;
    double max_hum = 0;

    for (int i = 0; i < 4; i++) {
        void *buf = NULL;
        uint32_t size = 0;
        ret = dmic_read(dmic, 0, &buf, &size, 2000);
        if (ret < 0 || !buf) break;

        int16_t *samples = (int16_t *)buf;
        int n = size / sizeof(int16_t);

        for (int j = 0; j < n; j++) {
            int32_t s = samples[j];
            total_sq += s * s;
        }
        total_n += n;

        double mag_50 = mic_goertzel(samples, n, 50, SAMPLE_RATE);
        double mag_60 = mic_goertzel(samples, n, 60, SAMPLE_RATE);
        double hum = (mag_50 > mag_60) ? mag_50 : mag_60;
        if (hum > max_hum) max_hum = hum;

        k_mem_slab_free(&shared_mic_slab, buf);
    }

    dmic_trigger(dmic, DMIC_TRIGGER_STOP);
    mic_off();

    if (total_n == 0) {
        shell_print(sh, "RESULT:noisefloor:FAIL:no samples captured");
        return -EIO;
    }

    uint32_t rms = (uint32_t)sqrt((double)total_sq / total_n);

    /* Noise floor thresholds:
     * RMS < 500: quiet environment, good for audio quality testing
     * RMS 500-2000: moderate ambient, SNR tests may be affected
     * RMS > 2000: too noisy, audio quality tests unreliable */
    const char *verdict;
    const char *advice;
    if (rms < 500) {
        verdict = "PASS";
        advice = "environment suitable for audio quality testing";
    } else if (rms < 2000) {
        verdict = "WARN";
        advice = "moderate ambient noise — SNR tests may have reduced margin";
    } else {
        verdict = "FAIL";
        advice = "too noisy for reliable audio testing — use acoustic enclosure";
    }

    shell_print(sh, "RESULT:noisefloor:%s:rms=%u hum_mag=%u %s",
                verdict, rms, (uint32_t)max_hum, advice);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_mic,
    SHELL_CMD_ARG(capture, NULL, "Capture audio as text [seconds]", cmd_mic_capture, 1, 1),
    SHELL_CMD_ARG(capture_bin, NULL, "Capture audio as raw LE16 binary [seconds, max 5]",
                  cmd_mic_capture_bin, 1, 1),
    SHELL_CMD_ARG(tone, NULL, "Test for tone at freq [hz]", cmd_mic_tone, 2, 0),
    SHELL_CMD(noisefloor, NULL, "Measure ambient noise floor (run before audio tests)",
              cmd_mic_noisefloor),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(mic, &sub_mic, "Microphone commands", NULL);

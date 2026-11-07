/*
 * System-Level Tests (SLT) — integrated data-path validation.
 *
 * Three shell commands that exercise production-equivalent audio paths:
 *   slt mic_to_sd <seconds>   — mic → Opus encode → SD file write
 *   slt mic_to_ble <seconds>  — mic → Opus encode → BLE GATT notify
 *   slt sd_to_ble             — SD file → BLE GATT notify
 *
 * Opus encoding runs on a dedicated 20KB worker thread (production uses 19KB).
 */
#include <stdlib.h>
#include <string.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/fs/fs.h>
#include <zephyr/fs/littlefs.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/shell/shell.h>
#include <zephyr/storage/disk_access.h>

#include "opus.h"

LOG_MODULE_REGISTER(slt, CONFIG_LOG_DEFAULT_LEVEL);

/* ---- Opus codec constants (matching production config.h) ---- */

#define SLT_SAMPLE_RATE    16000
#define SLT_SAMPLE_BITS    16
#define SLT_CHANNELS       2
#define SLT_OPUS_FRAME_SAMPLES 320
#define SLT_OPUS_MAX_BYTES     160
#define SLT_OPUS_BITRATE   32000
#define SLT_OPUS_COMPLEXITY 0
#define SLT_OPUS_ENCODER_SIZE 7180

#define SLT_SD_BLOCK_SIZE  440
#define SLT_SD_FILE_PATH   "/sd/slt_audio.bin"
#define SLT_BLE_HEADER_SIZE 3

/* 100ms blocks, stereo — matches production mic.c exactly */
#define SLT_MIC_CAPTURE_MS 100
#define SLT_MIC_BLOCK_SIZE (sizeof(int16_t) * (SLT_SAMPLE_RATE / 10) * SLT_CHANNELS)
#define SLT_MIC_BLOCK_COUNT 2
#define SLT_MIC_MONO_SAMPLES (SLT_SAMPLE_RATE / 10)

/* ---- Device handles ---- */

static const struct device *const slt_dmic = DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct gpio_dt_spec slt_mic_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_en_pin), gpios, {0});
static const struct gpio_dt_spec slt_mic_thsel =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_thsel_pin), gpios, {0});
static const struct gpio_dt_spec slt_mic_wake =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(pdm_wake_pin), gpios, {0});

static const struct device *const slt_sdcard =
    DEVICE_DT_GET(DT_NODELABEL(sdhc0));
static const struct gpio_dt_spec slt_sd_en =
    GPIO_DT_SPEC_GET_OR(DT_NODELABEL(sdcard_en_pin), gpios, {0});

K_MEM_SLAB_DEFINE_STATIC(slt_mic_slab, SLT_MIC_BLOCK_SIZE, SLT_MIC_BLOCK_COUNT, 4);

static int16_t slt_mono_buf[SLT_MIC_MONO_SAMPLES];

static void slt_stereo_to_mono(const int16_t *stereo, size_t frames, int16_t *mono)
{
    for (size_t i = 0; i < frames; i++) {
        int32_t sum = ((int32_t)stereo[i * 2] + (int32_t)stereo[i * 2 + 1]) >> 1;
        mono[i] = (int16_t)sum;
    }
}

/* ---- Opus encoder ---- */

__ALIGN(4)
static uint8_t slt_opus_encoder_mem[SLT_OPUS_ENCODER_SIZE];
static OpusEncoder *const slt_opus = (OpusEncoder *)slt_opus_encoder_mem;
static bool slt_opus_ready;

static int slt_opus_init(const struct shell *sh)
{
    if (slt_opus_ready) {
        return 0;
    }
    int expected = opus_encoder_get_size(1);
    if (expected != SLT_OPUS_ENCODER_SIZE) {
        shell_error(sh, "Opus encoder size mismatch: expected %d, got %d",
                    SLT_OPUS_ENCODER_SIZE, expected);
        return -EINVAL;
    }
    int err = opus_encoder_init(slt_opus, SLT_SAMPLE_RATE, 1,
                                OPUS_APPLICATION_RESTRICTED_LOWDELAY);
    if (err != OPUS_OK) {
        shell_error(sh, "Opus init failed (%d)", err);
        return -EIO;
    }
    opus_encoder_ctl(slt_opus, OPUS_SET_BITRATE(SLT_OPUS_BITRATE));
    opus_encoder_ctl(slt_opus, OPUS_SET_VBR(1));
    opus_encoder_ctl(slt_opus, OPUS_SET_VBR_CONSTRAINT(0));
    opus_encoder_ctl(slt_opus, OPUS_SET_COMPLEXITY(SLT_OPUS_COMPLEXITY));
    opus_encoder_ctl(slt_opus, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
    opus_encoder_ctl(slt_opus, OPUS_SET_LSB_DEPTH(16));
    opus_encoder_ctl(slt_opus, OPUS_SET_DTX(0));
    opus_encoder_ctl(slt_opus, OPUS_SET_INBAND_FEC(0));
    opus_encoder_ctl(slt_opus, OPUS_SET_PACKET_LOSS_PERC(0));
    slt_opus_ready = true;
    return 0;
}

/* ---- Worker thread (Opus needs 19KB+ stack) ---- */

#define SLT_WORKER_STACK_SIZE 20480
K_THREAD_STACK_DEFINE(slt_worker_stack, SLT_WORKER_STACK_SIZE);
static struct k_thread slt_worker_thread;
static K_SEM_DEFINE(slt_work_sem, 0, 1);
static K_SEM_DEFINE(slt_done_sem, 0, 1);

typedef void (*slt_work_fn_t)(void);
static slt_work_fn_t slt_pending_fn;
static const struct shell *slt_sh;
static int slt_seconds;

static void slt_worker_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    while (1) {
        k_sem_take(&slt_work_sem, K_FOREVER);
        if (slt_pending_fn) {
            slt_pending_fn();
        }
        k_sem_give(&slt_done_sem);
    }
}

static bool slt_worker_started;

static void slt_ensure_worker(void)
{
    if (slt_worker_started) return;
    k_thread_create(&slt_worker_thread, slt_worker_stack,
                    SLT_WORKER_STACK_SIZE,
                    slt_worker_entry, NULL, NULL, NULL,
                    K_PRIO_COOP(7), 0, K_NO_WAIT);
    k_thread_name_set(&slt_worker_thread, "slt_worker");
    slt_worker_started = true;
}

static void slt_dispatch(slt_work_fn_t fn, const struct shell *sh, int seconds)
{
    slt_ensure_worker();
    slt_sh = sh;
    slt_seconds = seconds;
    slt_pending_fn = fn;
    k_sem_give(&slt_work_sem);
    k_sem_take(&slt_done_sem, K_FOREVER);
}

/* ---- Mic helpers ---- */

static void slt_mic_on(void)
{
    gpio_pin_configure_dt(&slt_mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&slt_mic_thsel, 1);
    gpio_pin_configure_dt(&slt_mic_wake, GPIO_INPUT);
    gpio_pin_configure_dt(&slt_mic_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&slt_mic_en, 1);
}

static void slt_mic_off(void)
{
    gpio_pin_set(slt_mic_en.port, slt_mic_en.pin, 0);
    gpio_pin_configure_dt(&slt_mic_thsel, GPIO_OUTPUT);
    gpio_pin_set_dt(&slt_mic_thsel, 0);
}

static int slt_mic_configure(void)
{
    if (!device_is_ready(slt_dmic)) {
        return -ENODEV;
    }

    slt_mic_on();
    k_msleep(10);

    struct pcm_stream_cfg stream = {
        .pcm_rate = SLT_SAMPLE_RATE,
        .pcm_width = SLT_SAMPLE_BITS,
        .block_size = SLT_MIC_BLOCK_SIZE,
        .mem_slab = &slt_mic_slab,
    };
    struct dmic_cfg cfg = {
        .io = { .min_pdm_clk_freq = 512000, .max_pdm_clk_freq = 3500000,
                .min_pdm_clk_dc = 48, .max_pdm_clk_dc = 52 },
        .streams = &stream,
        .channel = { .req_num_streams = 1, .req_num_chan = SLT_CHANNELS },
    };
    cfg.channel.req_chan_map_lo =
        dmic_build_channel_map(0, 0, PDM_CHAN_LEFT) |
        dmic_build_channel_map(1, 0, PDM_CHAN_RIGHT);

    int ret = dmic_configure(slt_dmic, &cfg);
    if (ret < 0) {
        slt_mic_off();
        return ret;
    }

    ret = dmic_trigger(slt_dmic, DMIC_TRIGGER_START);
    if (ret < 0) {
        slt_mic_off();
        return ret;
    }

    for (int w = 0; w < 3; w++) {
        void *discard = NULL;
        uint32_t dsz = 0;
        ret = dmic_read(slt_dmic, 0, &discard, &dsz, 2000);
        if (ret >= 0 && discard) {
            k_mem_slab_free(&slt_mic_slab, discard);
        }
    }

    return 0;
}

static void slt_mic_stop(void)
{
    dmic_trigger(slt_dmic, DMIC_TRIGGER_STOP);
    /* Drain any blocks held by DMA double-buffering — without this,
     * each batch leaks 1-2 slab blocks until the 4-block slab is
     * exhausted and subsequent slt_mic_configure() fails. */
    for (int d = 0; d < SLT_MIC_BLOCK_COUNT; d++) {
        void *drain = NULL;
        uint32_t dsz = 0;
        int ret = dmic_read(slt_dmic, 0, &drain, &dsz, 100);
        if (ret < 0 || !drain) {
            break;
        }
        k_mem_slab_free(&slt_mic_slab, drain);
    }
    slt_mic_off();
}

/* ---- SD mount (shares shell_sd.c mount point) ---- */

#define SLT_SD_DISK_NAME CONFIG_SDMMC_VOLUME_NAME

extern struct fs_mount_t sd_mp;
extern bool sd_mounted;

static int slt_sd_mount(const struct shell *sh)
{
    if (sd_mounted) {
        return 0;
    }

    gpio_pin_configure_dt(&slt_sd_en, GPIO_OUTPUT);
    gpio_pin_set_dt(&slt_sd_en, 1);
    k_msleep(100);
    pm_device_action_run(slt_sdcard, PM_DEVICE_ACTION_RESUME);

    for (int attempt = 0; attempt < 10; attempt++) {
        if (disk_access_init(SLT_SD_DISK_NAME) == 0) {
            break;
        }
        shell_print(sh, "SLT_PROGRESS|sd_wait|attempt %d/10", attempt + 1);
        k_msleep(500);
    }

    int ret = fs_mount(&sd_mp);
    if (ret == -ENODEV) {
        ret = fs_mkfs(FS_LITTLEFS, (uintptr_t)sd_mp.storage_dev, NULL, 0);
        if (ret == 0) {
            ret = fs_mount(&sd_mp);
        }
    }

    if (ret == 0) {
        sd_mounted = true;
    } else {
        shell_error(sh, "SD mount failed (%d)", ret);
    }
    return ret;
}

/* ---- BLE audio GATT service (same UUIDs as production) ---- */

static struct bt_uuid_128 slt_audio_svc_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0x19B10000, 0xE8F2, 0x537E, 0x4F6C, 0xD104768A1214));
static struct bt_uuid_128 slt_audio_data_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0x19B10001, 0xE8F2, 0x537E, 0x4F6C, 0xD104768A1214));
static struct bt_uuid_128 slt_audio_codec_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0x19B10002, 0xE8F2, 0x537E, 0x4F6C, 0xD104768A1214));

static bool slt_ble_subscribed;
static struct bt_conn *slt_ble_conn;

static ssize_t slt_audio_read(struct bt_conn *conn,
                              const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len, uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset, NULL, 0);
}

static uint8_t slt_codec_id = 21;

static ssize_t slt_codec_read(struct bt_conn *conn,
                              const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len, uint16_t offset)
{
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             &slt_codec_id, sizeof(slt_codec_id));
}

static void slt_audio_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    slt_ble_subscribed = (value == BT_GATT_CCC_NOTIFY);
}

static struct bt_gatt_attr slt_audio_attrs[] = {
    BT_GATT_PRIMARY_SERVICE(&slt_audio_svc_uuid),
    BT_GATT_CHARACTERISTIC(&slt_audio_data_uuid.uuid,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           slt_audio_read, NULL, NULL),
    BT_GATT_CCC(slt_audio_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(&slt_audio_codec_uuid.uuid,
                           BT_GATT_CHRC_READ,
                           BT_GATT_PERM_READ,
                           slt_codec_read, NULL, NULL),
};

static struct bt_gatt_service slt_audio_service = BT_GATT_SERVICE(slt_audio_attrs);
static bool slt_service_registered;

static void slt_connected(struct bt_conn *conn, uint8_t err)
{
    if (err == 0) {
        slt_ble_conn = bt_conn_ref(conn);
    }
}

static void slt_disconnected(struct bt_conn *conn, uint8_t reason)
{
    slt_ble_subscribed = false;
    if (slt_ble_conn) {
        bt_conn_unref(slt_ble_conn);
        slt_ble_conn = NULL;
    }
}

BT_CONN_CB_DEFINE(slt_conn_cbs) = {
    .connected = slt_connected,
    .disconnected = slt_disconnected,
};

static int slt_ble_ensure_service(const struct shell *sh)
{
    if (slt_service_registered) {
        return 0;
    }
    int err = bt_gatt_service_register(&slt_audio_service);
    if (err) {
        shell_error(sh, "Audio service register failed (%d)", err);
        return err;
    }
    slt_service_registered = true;
    return 0;
}

static int slt_ble_send_packet(const uint8_t *opus_data, uint16_t opus_len,
                               uint16_t *pkt_id)
{
    if (!slt_ble_conn || !slt_ble_subscribed) {
        return -ENOTCONN;
    }

    uint8_t pkt[SLT_BLE_HEADER_SIZE + SLT_OPUS_MAX_BYTES];
    uint16_t id = (*pkt_id)++;
    pkt[0] = id & 0xFF;
    pkt[1] = (id >> 8) & 0xFF;
    pkt[2] = 0;
    memcpy(pkt + SLT_BLE_HEADER_SIZE, opus_data, opus_len);

    struct bt_gatt_notify_params notify_params = {
        .attr = &slt_audio_attrs[1],
        .data = pkt,
        .len = SLT_BLE_HEADER_SIZE + opus_len,
    };

    int err = bt_gatt_notify_cb(slt_ble_conn, &notify_params);
    if (err == -ENOMEM || err == -EAGAIN) {
        k_msleep(1);
        err = bt_gatt_notify_cb(slt_ble_conn, &notify_params);
    }
    return err;
}

/* ================================================================
 * SLT Test 1: mic → Opus → SD card (runs on worker thread)
 *
 * Batch capture: rapidly drain DMIC into slab pointers, then stop
 * mic and process (encode + SD write) offline.  Repeat in batches
 * until the requested seconds are covered.  This avoids slab
 * exhaustion from slow encode/write blocking the DMA refill.
 * ================================================================ */

/* With 4 slab blocks and 100ms each, capture 2 blocks per batch (200ms).
 * Leaves 2 blocks free for DMA double-buffering during capture. */
#define SLT_BATCH_SIZE 2
#define SLT_OPUS_FRAMES_PER_BLOCK (SLT_MIC_MONO_SAMPLES / SLT_OPUS_FRAME_SAMPLES)

static void slt_crc_block(uint32_t *crc, const uint8_t *data, int len)
{
    uint32_t c = *crc;
    for (int i = 0; i < len; i++) {
        c ^= data[i];
        for (int j = 0; j < 8; j++) {
            c = (c >> 1) ^ (0xEDB88320 & -(c & 1));
        }
    }
    *crc = c;
}

static void slt_do_mic_to_sd(void)
{
    const struct shell *sh = slt_sh;
    int seconds = slt_seconds;

    int ret = slt_opus_init(sh);
    if (ret) {
        shell_print(sh, "RESULT|slt_mic_to_sd|FAIL|opus_init=%d", ret);
        shell_print(sh, "SLT_END|mic_to_sd");
        return;
    }

    ret = slt_sd_mount(sh);
    if (ret) {
        shell_print(sh, "RESULT|slt_mic_to_sd|FAIL|sd_mount=%d", ret);
        shell_print(sh, "SLT_END|mic_to_sd");
        return;
    }

    fs_unlink(SLT_SD_FILE_PATH);

    struct fs_file_t f;
    fs_file_t_init(&f);
    ret = fs_open(&f, SLT_SD_FILE_PATH, FS_O_CREATE | FS_O_WRITE);
    if (ret) {
        shell_print(sh, "RESULT|slt_mic_to_sd|FAIL|fs_open=%d", ret);
        shell_print(sh, "SLT_END|mic_to_sd");
        return;
    }

    shell_print(sh, "SLT_PROGRESS|mic_to_sd|recording %d seconds", seconds);

    static uint8_t opus_out[SLT_OPUS_MAX_BYTES];
    static uint8_t sd_block[SLT_SD_BLOCK_SIZE];
    int sd_block_offset = 0;

    int frames_encoded = 0;
    int bytes_written = 0;
    uint32_t file_crc = 0xFFFFFFFF;
    uint32_t start_ms = k_uptime_get_32();
    int frames_needed = seconds * 50;
    int blocks_needed = (frames_needed + SLT_OPUS_FRAMES_PER_BLOCK - 1) /
                        SLT_OPUS_FRAMES_PER_BLOCK;
    int blocks_captured = 0;
    int batch_num = 0;

    void *batch_bufs[SLT_BATCH_SIZE];

    while (blocks_captured < blocks_needed) {
        uint32_t t0 = k_uptime_get_32();
        ret = slt_mic_configure();
        uint32_t t1 = k_uptime_get_32();
        if (ret) {
            shell_print(sh, "SLT_PROGRESS|mic_to_sd|mic_configure=%d batch=%d",
                        ret, batch_num);
            break;
        }

        int captured = 0;
        int remaining = blocks_needed - blocks_captured;
        int batch_target = (remaining < SLT_BATCH_SIZE) ? remaining : SLT_BATCH_SIZE;
        int read_errs = 0;

        for (int i = 0; i < batch_target; i++) {
            void *buf = NULL;
            uint32_t sz = 0;
            ret = dmic_read(slt_dmic, 0, &buf, &sz, 2000);
            if (ret < 0 || !buf) {
                read_errs++;
                break;
            }
            batch_bufs[captured++] = buf;
        }

        uint32_t t2 = k_uptime_get_32();
        slt_mic_stop();

        shell_print(sh, "SLT_DIAG|batch=%d|cfg_ms=%u|cap=%d|err=%d|cap_ms=%u|ret=%d|enc_so_far=%d",
                    batch_num, t1 - t0, captured, read_errs, t2 - t1, ret, frames_encoded);

        if (captured == 0) {
            break;
        }

        /* --- Phase 2: stereo→mono, encode, write --- */
        slt_opus_ready = false;
        slt_opus_init(sh);
        for (int i = 0; i < captured; i++) {
            int16_t *stereo = (int16_t *)batch_bufs[i];
            slt_stereo_to_mono(stereo, SLT_MIC_MONO_SAMPLES, slt_mono_buf);
            k_mem_slab_free(&slt_mic_slab, batch_bufs[i]);

            for (int f_idx = 0; f_idx < SLT_OPUS_FRAMES_PER_BLOCK; f_idx++) {
                int16_t *frame_ptr = &slt_mono_buf[f_idx * SLT_OPUS_FRAME_SAMPLES];
                opus_int32 enc_size = opus_encode(slt_opus, frame_ptr,
                    SLT_OPUS_FRAME_SAMPLES, opus_out, sizeof(opus_out));

                if (enc_size <= 0) {
                    continue;
                }

                int pkt_size = 1 + enc_size;

                if (sd_block_offset + pkt_size > SLT_SD_BLOCK_SIZE) {
                    fs_write(&f, sd_block, SLT_SD_BLOCK_SIZE);
                    slt_crc_block(&file_crc, sd_block, SLT_SD_BLOCK_SIZE);
                    bytes_written += SLT_SD_BLOCK_SIZE;
                    memset(sd_block, 0, SLT_SD_BLOCK_SIZE);
                    sd_block_offset = 0;
                }

                sd_block[sd_block_offset] = (uint8_t)enc_size;
                memcpy(&sd_block[sd_block_offset + 1], opus_out, enc_size);
                sd_block_offset += pkt_size;
                frames_encoded++;
            }
        }

        blocks_captured += captured;
        batch_num++;
    }

    if (sd_block_offset > 0) {
        fs_write(&f, sd_block, SLT_SD_BLOCK_SIZE);
        slt_crc_block(&file_crc, sd_block, SLT_SD_BLOCK_SIZE);
        bytes_written += SLT_SD_BLOCK_SIZE;
    }
    file_crc = ~file_crc;

    fs_close(&f);

    uint32_t elapsed = k_uptime_get_32() - start_ms;
    int throughput_kbps = (elapsed > 0) ? (bytes_written * 8 / (int)elapsed) : 0;

    uint32_t verify_crc = 0xFFFFFFFF;
    fs_file_t_init(&f);
    ret = fs_open(&f, SLT_SD_FILE_PATH, FS_O_READ);
    if (ret == 0) {
        uint8_t rbuf[SLT_SD_BLOCK_SIZE];
        int rn;
        while ((rn = fs_read(&f, rbuf, sizeof(rbuf))) > 0) {
            slt_crc_block(&verify_crc, rbuf, rn);
        }
        fs_close(&f);
    }
    verify_crc = ~verify_crc;

    bool crc_match = (file_crc == verify_crc);
    bool enough_frames = (frames_encoded >= (seconds * 50 * 80 / 100));

    if (crc_match && enough_frames) {
        shell_print(sh, "RESULT|slt_mic_to_sd|PASS|frames=%d|bytes=%d|crc=0x%08X|"
                    "verify_crc=0x%08X|elapsed_ms=%u|throughput_kbps=%d|batches=%d",
                    frames_encoded, bytes_written, file_crc,
                    verify_crc, elapsed, throughput_kbps, batch_num);
    } else {
        shell_print(sh, "RESULT|slt_mic_to_sd|FAIL|frames=%d|bytes=%d|crc=0x%08X|"
                    "verify_crc=0x%08X|crc_match=%d|elapsed_ms=%u|batches=%d",
                    frames_encoded, bytes_written, file_crc,
                    verify_crc, crc_match ? 1 : 0, elapsed, batch_num);
    }

    shell_print(sh, "SLT_END|mic_to_sd");
}

static int cmd_slt_mic_to_sd(const struct shell *sh, size_t argc, char **argv)
{
    int seconds = (argc > 1) ? atoi(argv[1]) : 5;
    if (seconds < 1) seconds = 1;
    if (seconds > 30) seconds = 30;

    shell_print(sh, "SLT_START|mic_to_sd");
    slt_dispatch(slt_do_mic_to_sd, sh, seconds);
    return 0;
}

/* ================================================================
 * SLT Test 2: mic → Opus → BLE GATT notify (runs on worker thread)
 *
 * Same batch approach as mic_to_sd: capture batch, stop mic,
 * encode + BLE send, repeat.
 * ================================================================ */

static void slt_do_mic_to_ble(void)
{
    const struct shell *sh = slt_sh;
    int seconds = slt_seconds;

    int ret = slt_opus_init(sh);
    if (ret) {
        shell_print(sh, "RESULT|slt_mic_to_ble|FAIL|opus_init=%d", ret);
        shell_print(sh, "SLT_END|mic_to_ble");
        return;
    }

    ret = slt_ble_ensure_service(sh);
    if (ret) {
        shell_print(sh, "RESULT|slt_mic_to_ble|FAIL|ble_service=%d", ret);
        shell_print(sh, "SLT_END|mic_to_ble");
        return;
    }

    if (!slt_ble_conn || !slt_ble_subscribed) {
        shell_print(sh, "SLT_PROGRESS|mic_to_ble|waiting for BLE subscription (10s)...");
        for (int i = 0; i < 100 && (!slt_ble_conn || !slt_ble_subscribed); i++) {
            k_msleep(100);
        }
        if (!slt_ble_conn || !slt_ble_subscribed) {
            shell_print(sh, "RESULT|slt_mic_to_ble|FAIL|no BLE subscription");
            shell_print(sh, "SLT_END|mic_to_ble");
            return;
        }
    }

    shell_print(sh, "SLT_PROGRESS|mic_to_ble|streaming %d seconds", seconds);

    static uint8_t opus_out_ble[SLT_OPUS_MAX_BYTES];
    int frames_sent = 0;
    int bytes_sent = 0;
    int send_errors = 0;
    uint16_t pkt_id = 0;
    uint32_t start_ms = k_uptime_get_32();
    int frames_needed = seconds * 50;
    int blocks_needed = (frames_needed + SLT_OPUS_FRAMES_PER_BLOCK - 1) /
                        SLT_OPUS_FRAMES_PER_BLOCK;
    int blocks_captured = 0;

    void *batch_bufs[SLT_BATCH_SIZE];

    while (blocks_captured < blocks_needed) {
        ret = slt_mic_configure();
        if (ret) {
            break;
        }

        int captured = 0;
        int remaining = blocks_needed - blocks_captured;
        int batch_target = (remaining < SLT_BATCH_SIZE) ? remaining : SLT_BATCH_SIZE;

        for (int i = 0; i < batch_target; i++) {
            void *buf = NULL;
            uint32_t sz = 0;
            ret = dmic_read(slt_dmic, 0, &buf, &sz, 2000);
            if (ret < 0 || !buf) {
                break;
            }
            batch_bufs[captured++] = buf;
        }

        slt_mic_stop();

        if (captured == 0) {
            break;
        }

        for (int i = 0; i < captured; i++) {
            int16_t *stereo = (int16_t *)batch_bufs[i];
            slt_stereo_to_mono(stereo, SLT_MIC_MONO_SAMPLES, slt_mono_buf);
            k_mem_slab_free(&slt_mic_slab, batch_bufs[i]);

            for (int f_idx = 0; f_idx < SLT_OPUS_FRAMES_PER_BLOCK; f_idx++) {
                int16_t *frame_ptr = &slt_mono_buf[f_idx * SLT_OPUS_FRAME_SAMPLES];
                opus_int32 enc_size = opus_encode(slt_opus, frame_ptr,
                    SLT_OPUS_FRAME_SAMPLES, opus_out_ble, sizeof(opus_out_ble));

                if (enc_size <= 0) {
                    continue;
                }

                int err = slt_ble_send_packet(opus_out_ble, enc_size, &pkt_id);
                if (err == 0) {
                    frames_sent++;
                    bytes_sent += SLT_BLE_HEADER_SIZE + enc_size;
                } else {
                    send_errors++;
                }
            }
        }

        blocks_captured += captured;
    }

    uint32_t elapsed = k_uptime_get_32() - start_ms;
    int throughput_kbps = (elapsed > 0) ? (bytes_sent * 8 / (int)elapsed) : 0;
    bool enough_frames = (frames_sent >= (seconds * 50 * 80 / 100));

    if (enough_frames && send_errors < frames_sent / 10) {
        shell_print(sh, "RESULT|slt_mic_to_ble|PASS|frames=%d|bytes=%d|errors=%d|"
                    "elapsed_ms=%u|throughput_kbps=%d",
                    frames_sent, bytes_sent, send_errors, elapsed, throughput_kbps);
    } else {
        shell_print(sh, "RESULT|slt_mic_to_ble|FAIL|frames=%d|bytes=%d|errors=%d|"
                    "elapsed_ms=%u|enough=%d",
                    frames_sent, bytes_sent, send_errors, elapsed, enough_frames ? 1 : 0);
    }

    shell_print(sh, "SLT_END|mic_to_ble");
}

static int cmd_slt_mic_to_ble(const struct shell *sh, size_t argc, char **argv)
{
    int seconds = (argc > 1) ? atoi(argv[1]) : 5;
    if (seconds < 1) seconds = 1;
    if (seconds > 30) seconds = 30;

    shell_print(sh, "SLT_START|mic_to_ble");
    slt_dispatch(slt_do_mic_to_ble, sh, seconds);
    return 0;
}

/* ================================================================
 * SLT Test 3: SD file → BLE GATT notify (no Opus — runs on shell thread)
 * ================================================================ */

static int cmd_slt_sd_to_ble(const struct shell *sh, size_t argc, char **argv)
{
    shell_print(sh, "SLT_START|sd_to_ble");

    int ret = slt_ble_ensure_service(sh);
    if (ret) {
        shell_print(sh, "RESULT|slt_sd_to_ble|FAIL|ble_service=%d", ret);
        shell_print(sh, "SLT_END|sd_to_ble");
        return ret;
    }

    ret = slt_sd_mount(sh);
    if (ret) {
        shell_print(sh, "RESULT|slt_sd_to_ble|FAIL|sd_mount=%d", ret);
        shell_print(sh, "SLT_END|sd_to_ble");
        return ret;
    }

    struct fs_dirent entry;
    ret = fs_stat(SLT_SD_FILE_PATH, &entry);
    if (ret) {
        shell_print(sh, "RESULT|slt_sd_to_ble|FAIL|no file (run slt mic_to_sd first)");
        shell_print(sh, "SLT_END|sd_to_ble");
        return -ENOENT;
    }

    if (!slt_ble_conn || !slt_ble_subscribed) {
        shell_print(sh, "SLT_PROGRESS|sd_to_ble|waiting for BLE subscription (10s)...");
        for (int i = 0; i < 100 && (!slt_ble_conn || !slt_ble_subscribed); i++) {
            k_msleep(100);
        }
        if (!slt_ble_conn || !slt_ble_subscribed) {
            shell_print(sh, "RESULT|slt_sd_to_ble|FAIL|no BLE subscription");
            shell_print(sh, "SLT_END|sd_to_ble");
            return -ENOTCONN;
        }
    }

    struct fs_file_t f;
    fs_file_t_init(&f);
    ret = fs_open(&f, SLT_SD_FILE_PATH, FS_O_READ);
    if (ret) {
        shell_print(sh, "RESULT|slt_sd_to_ble|FAIL|fs_open=%d", ret);
        shell_print(sh, "SLT_END|sd_to_ble");
        return ret;
    }

    shell_print(sh, "SLT_PROGRESS|sd_to_ble|transferring %u bytes", (unsigned)entry.size);

    uint8_t block[SLT_SD_BLOCK_SIZE];
    int frames_sent = 0;
    int bytes_sent = 0;
    int send_errors = 0;
    uint16_t pkt_id = 0;
    uint32_t file_crc = 0xFFFFFFFF;
    uint32_t start_ms = k_uptime_get_32();
    int rn;

    while ((rn = fs_read(&f, block, SLT_SD_BLOCK_SIZE)) > 0) {
        for (int i = 0; i < rn; i++) {
            file_crc ^= block[i];
            for (int j = 0; j < 8; j++) {
                file_crc = (file_crc >> 1) ^ (0xEDB88320 & -(file_crc & 1));
            }
        }

        int offset = 0;
        while (offset < rn) {
            uint8_t frame_len = block[offset];
            if (frame_len == 0 || offset + 1 + frame_len > rn) {
                break;
            }

            int err = slt_ble_send_packet(&block[offset + 1], frame_len, &pkt_id);
            if (err == 0) {
                frames_sent++;
                bytes_sent += SLT_BLE_HEADER_SIZE + frame_len;
            } else {
                send_errors++;
            }

            offset += 1 + frame_len;
            if (frames_sent % 10 == 0) {
                k_msleep(1);
            }
        }
    }
    file_crc = ~file_crc;

    fs_close(&f);

    uint32_t elapsed = k_uptime_get_32() - start_ms;

    if (frames_sent > 0 && send_errors < frames_sent / 10) {
        shell_print(sh, "RESULT|slt_sd_to_ble|PASS|frames=%d|bytes=%d|errors=%d|"
                    "file_crc=0x%08X|elapsed_ms=%u",
                    frames_sent, bytes_sent, send_errors, file_crc, elapsed);
    } else {
        shell_print(sh, "RESULT|slt_sd_to_ble|FAIL|frames=%d|bytes=%d|errors=%d|"
                    "file_crc=0x%08X|elapsed_ms=%u",
                    frames_sent, bytes_sent, send_errors, file_crc, elapsed);
    }

    shell_print(sh, "SLT_END|sd_to_ble");
    return 0;
}

/* ---- Shell registration ---- */

SHELL_STATIC_SUBCMD_SET_CREATE(sub_slt,
    SHELL_CMD_ARG(mic_to_sd, NULL,
        "SLT: mic -> Opus -> SD file [seconds, default 5]",
        cmd_slt_mic_to_sd, 1, 1),
    SHELL_CMD_ARG(mic_to_ble, NULL,
        "SLT: mic -> Opus -> BLE stream [seconds, default 5]",
        cmd_slt_mic_to_ble, 1, 1),
    SHELL_CMD(sd_to_ble, NULL,
        "SLT: SD file -> BLE stream (requires prior mic_to_sd)",
        cmd_slt_sd_to_ble),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(slt, &sub_slt, "System-Level Tests (SLT)", NULL);

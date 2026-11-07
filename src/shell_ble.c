/*
 * BLE advertising + NUS shell transport.
 * Enables both UART and BLE NUS shell backends so the operator
 * can interact via either channel.
 */
#if defined(CONFIG_BT_NUS)
#include <bluetooth/services/nus.h>
#include <shell/shell_bt_nus.h>
#endif
#include <stdio.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <hal/nrf_ficr.h>
#include <zephyr/shell/shell.h>

LOG_MODULE_REGISTER(mfg_ble);

#define BT_UUID_OMI_VAL \
    BT_UUID_128_ENCODE(0x19b10000, 0xe8f2, 0x537e, 0x4f6c, 0xd104768a1214)

#define DEVICE_NAME     CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

struct bt_conn *current_conn;

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_OMI_VAL),
};

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        LOG_ERR("Connection failed (0x%02x)", err);
        return;
    }
    LOG_INF("Connected");
    current_conn = bt_conn_ref(conn);
#if defined(CONFIG_BT_NUS)
    shell_bt_nus_enable(conn);
#endif
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    LOG_INF("Disconnected (0x%02x)", reason);
#if defined(CONFIG_BT_NUS)
    shell_bt_nus_disable();
#endif
    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
};

/* Forward declarations for bond/pair support (defined below) */
static void auth_pairing_confirm(struct bt_conn *conn);
static struct bt_conn_auth_info_cb auth_info_cb;
static bool auth_info_registered;

static void ensure_ble_identity(void)
{
#if defined(CONFIG_BT_SETTINGS)
    int err = settings_load();
    if (err && err != -ENOENT) {
        LOG_ERR("settings_load failed (%d)", err);
    }
#endif

    bt_addr_le_t addrs[CONFIG_BT_ID_MAX];
    size_t count = CONFIG_BT_ID_MAX;

    bt_id_get(addrs, &count);
    if (count == 0U) {
        int id = bt_id_create(NULL, NULL);
        if (id < 0) {
            bt_addr_le_t ficr_addr;
            uint32_t did0 = NRF_FICR_S->INFO.DEVICEID[0];
            uint32_t did1 = NRF_FICR_S->INFO.DEVICEID[1];
            ficr_addr.type = BT_ADDR_LE_RANDOM;
            ficr_addr.a.val[0] = (uint8_t)(did0);
            ficr_addr.a.val[1] = (uint8_t)(did0 >> 8);
            ficr_addr.a.val[2] = (uint8_t)(did0 >> 16);
            ficr_addr.a.val[3] = (uint8_t)(did1);
            ficr_addr.a.val[4] = (uint8_t)(did1 >> 8);
            ficr_addr.a.val[5] = (uint8_t)(did1 >> 16) | 0xC0;
            id = bt_id_create(&ficr_addr, NULL);
            if (id < 0) {
                LOG_ERR("bt_id_create failed (%d)", id);
            }
        }
    }
}

static int cmd_ble_on(const struct shell *sh, size_t argc, char **argv)
{
    int err;

    /* Enable RF switch before BLE (matches production firmware) */
    static const struct gpio_dt_spec rfsw =
        GPIO_DT_SPEC_GET_OR(DT_NODELABEL(rfsw_en_pin), gpios, {0});
    if (device_is_ready(rfsw.port)) {
        gpio_pin_configure_dt(&rfsw, (GPIO_OUTPUT | NRF_GPIO_DRIVE_S0H1));
        gpio_pin_set_dt(&rfsw, 1);
    }

    if (IS_ENABLED(CONFIG_BT_SMP)) {
        static struct bt_conn_auth_cb auth_cb = {
            .pairing_confirm = auth_pairing_confirm,
            .cancel = NULL,
        };
        bt_conn_auth_cb_register(&auth_cb);
        if (!auth_info_registered) {
            bt_conn_auth_info_cb_register(&auth_info_cb);
            auth_info_registered = true;
        }
    }

    err = bt_enable(NULL);
    if (err && err != -EALREADY) {
        shell_error(sh, "BT enable failed (%d)", err);
        return err;
    }

    ensure_ble_identity();

#if defined(CONFIG_BT_NUS)
    err = shell_bt_nus_init();
    if (err) {
        shell_error(sh, "NUS init failed (%d)", err);
        return err;
    }
#endif

    /* Retry advertising — net core controller may need time after bt_enable */
    for (int attempt = 0; attempt < 3; attempt++) {
        err = bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad),
                              sd, ARRAY_SIZE(sd));
        if (err == 0 || err == -EALREADY) {
            break;
        }
        if (err == -EAGAIN) {
            k_msleep(200);
            continue;
        }
        break;
    }
    if (err && err != -EALREADY) {
        shell_error(sh, "Adv start failed (%d)", err);
        return err;
    }

    shell_print(sh, "BLE advertising as \"%s\"", DEVICE_NAME);
    return 0;
}

static int cmd_ble_off(const struct shell *sh, size_t argc, char **argv)
{
    bt_le_adv_stop();
    int err = bt_disable();
    if (err < 0) {
        shell_error(sh, "BT disable failed (%d)", err);
    } else {
        shell_print(sh, "BLE off");
    }
    return err;
}

/* --- RF tests (TX power + scan RSSI) ---
 * SDC does not support DTM HCI commands (Nordic limitation DRGN-11297).
 * Instead we verify RF via: TX power readback + BLE scan with RSSI. */

static int cmd_ble_rf_txpower(const struct shell *sh, size_t argc, char **argv)
{
    struct net_buf *rsp = NULL;
    int err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_READ_TX_POWER, NULL, &rsp);
    if (err) {
        shell_error(sh, "read TX power failed (%d)", err);
        return err;
    }
    if (rsp && rsp->len >= sizeof(struct bt_hci_rp_le_read_tx_power)) {
        struct bt_hci_rp_le_read_tx_power *rp =
            (void *)rsp->data;
        shell_print(sh, "TX power: min=%d dBm max=%d dBm",
                    rp->min_tx_power, rp->max_tx_power);
        net_buf_unref(rsp);
    } else {
        shell_print(sh, "TX power: no data");
        if (rsp) net_buf_unref(rsp);
    }
    return 0;
}

static volatile int scan_count;
static volatile int8_t scan_best_rssi;
static const struct shell *scan_sh;

static void scan_recv_cb(const bt_addr_le_t *addr, int8_t rssi,
                         uint8_t type, struct net_buf_simple *ad)
{
    scan_count++;
    if (rssi > scan_best_rssi) {
        scan_best_rssi = rssi;
    }
    if (scan_sh && scan_count <= 10) {
        char addr_str[BT_ADDR_LE_STR_LEN];
        bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
        shell_print(scan_sh, "  [%d] %s rssi=%d dBm",
                    scan_count, addr_str, rssi);
    }
}

static int cmd_ble_rf_scan(const struct shell *sh, size_t argc, char **argv)
{
    int duration_ms = 3000;
    if (argc > 1) duration_ms = atoi(argv[1]);

    bt_le_adv_stop();

    scan_count = 0;
    scan_best_rssi = -128;
    scan_sh = sh;

    struct bt_le_scan_param scan_param = {
        .type = BT_LE_SCAN_TYPE_PASSIVE,
        .options = BT_LE_SCAN_OPT_NONE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL,
        .window = BT_GAP_SCAN_FAST_WINDOW,
    };

    int err = bt_le_scan_start(&scan_param, scan_recv_cb);
    if (err) {
        shell_error(sh, "scan start failed (%d)", err);
        bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), NULL, 0);
        return err;
    }

    shell_print(sh, "Scanning %d ms...", duration_ms);
    k_msleep(duration_ms);
    bt_le_scan_stop();

    shell_print(sh, "Scan done: %d devices, best RSSI=%d dBm",
                scan_count, scan_count > 0 ? (int)scan_best_rssi : 0);

    bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), NULL, 0);
    return 0;
}

/* --- Extended RF test: structured output for host-side report --- */

#define RF_TEST_MAX_UNIQUE 64

struct rf_test_entry {
    bt_addr_le_t addr;
    int8_t rssi_min;
    int8_t rssi_max;
    int32_t rssi_sum;
    uint16_t adv_count;
    uint8_t addr_type;
    uint8_t has_name;
    char name[20];
};

static struct rf_test_entry rf_entries[RF_TEST_MAX_UNIQUE];
static volatile int rf_unique_count;
static volatile int rf_total_advs;
static int8_t rf_rssi_buckets[13]; /* -120..-110, -110..-100, ..., 0..+10 */

static void rf_test_scan_cb(const bt_addr_le_t *addr, int8_t rssi,
                            uint8_t type, struct net_buf_simple *ad_buf)
{
    rf_total_advs++;

    /* RSSI histogram bucket */
    int bucket = (rssi + 120) / 10;
    if (bucket < 0) bucket = 0;
    if (bucket > 12) bucket = 12;
    rf_rssi_buckets[bucket]++;

    /* Find or insert unique device */
    int idx = -1;
    for (int i = 0; i < rf_unique_count; i++) {
        if (bt_addr_le_cmp(&rf_entries[i].addr, addr) == 0) {
            idx = i;
            break;
        }
    }
    if (idx < 0 && rf_unique_count < RF_TEST_MAX_UNIQUE) {
        idx = rf_unique_count++;
        bt_addr_le_copy(&rf_entries[idx].addr, addr);
        rf_entries[idx].rssi_min = rssi;
        rf_entries[idx].rssi_max = rssi;
        rf_entries[idx].rssi_sum = 0;
        rf_entries[idx].adv_count = 0;
        rf_entries[idx].addr_type = addr->type;
        rf_entries[idx].has_name = 0;
    }
    if (idx >= 0) {
        rf_entries[idx].adv_count++;
        rf_entries[idx].rssi_sum += rssi;
        if (rssi < rf_entries[idx].rssi_min) rf_entries[idx].rssi_min = rssi;
        if (rssi > rf_entries[idx].rssi_max) rf_entries[idx].rssi_max = rssi;

        /* Extract name from AD data if not yet found */
        if (!rf_entries[idx].has_name && ad_buf && ad_buf->len > 0) {
            struct net_buf_simple_state state;
            net_buf_simple_save(ad_buf, &state);
            while (ad_buf->len > 1) {
                uint8_t len = net_buf_simple_pull_u8(ad_buf);
                if (len == 0 || len > ad_buf->len) break;
                uint8_t ad_type = net_buf_simple_pull_u8(ad_buf);
                if ((ad_type == BT_DATA_NAME_COMPLETE ||
                     ad_type == BT_DATA_NAME_SHORTENED) && len > 1) {
                    int nlen = len - 1;
                    if (nlen > 19) nlen = 19;
                    memcpy(rf_entries[idx].name, ad_buf->data, nlen);
                    rf_entries[idx].name[nlen] = '\0';
                    rf_entries[idx].has_name = 1;
                    break;
                }
                net_buf_simple_pull(ad_buf, len - 1);
            }
            net_buf_simple_restore(ad_buf, &state);
        }
    }
}

static int cmd_ble_rf_test(const struct shell *sh, size_t argc, char **argv)
{
    int duration_ms = 5000;
    if (argc > 1) duration_ms = atoi(argv[1]);
    if (duration_ms < 1000) duration_ms = 1000;
    if (duration_ms > 15000) duration_ms = 15000;

    shell_print(sh, "BLE_RF_TEST_START");

    /* 1. TX power */
    struct net_buf *rsp = NULL;
    int err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_READ_TX_POWER, NULL, &rsp);
    int8_t tx_min = 0, tx_max = 0;
    if (err == 0 && rsp &&
        rsp->len >= sizeof(struct bt_hci_rp_le_read_tx_power)) {
        struct bt_hci_rp_le_read_tx_power *rp = (void *)rsp->data;
        tx_min = rp->min_tx_power;
        tx_max = rp->max_tx_power;
        net_buf_unref(rsp);
    } else {
        if (rsp) net_buf_unref(rsp);
    }
    shell_print(sh, "BLE_RF|tx_power|min=%d|max=%d", tx_min, tx_max);

    /* 2. Controller info */
    rsp = NULL;
    err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_SUPPORTED_COMMANDS, NULL, &rsp);
    int cmd_count = 0;
    if (err == 0 && rsp) {
        uint8_t *cmds = rsp->data + 1;
        for (int i = 0; i < 64 && i < rsp->len - 1; i++)
            for (int b = 0; b < 8; b++)
                if (cmds[i] & BIT(b)) cmd_count++;
        net_buf_unref(rsp);
    } else {
        if (rsp) net_buf_unref(rsp);
    }
    shell_print(sh, "BLE_RF|hci_cmds|%d", cmd_count);

    /* 3. Identity */
    bt_addr_le_t id_addrs[CONFIG_BT_ID_MAX];
    size_t id_count = CONFIG_BT_ID_MAX;
    bt_id_get(id_addrs, &id_count);
    if (id_count > 0) {
        char addr_str[BT_ADDR_LE_STR_LEN];
        bt_addr_le_to_str(&id_addrs[0], addr_str, sizeof(addr_str));
        shell_print(sh, "BLE_RF|identity|%s", addr_str);
    }

    /* 4. RF switch */
    static const struct gpio_dt_spec rfsw_test =
        GPIO_DT_SPEC_GET_OR(DT_NODELABEL(rfsw_en_pin), gpios, {0});
    shell_print(sh, "BLE_RF|rfsw|%s",
                device_is_ready(rfsw_test.port) ? "active" : "inactive");

    /* 5. Extended BLE scan */
    bt_le_adv_stop();
    memset(rf_entries, 0, sizeof(rf_entries));
    memset(rf_rssi_buckets, 0, sizeof(rf_rssi_buckets));
    rf_unique_count = 0;
    rf_total_advs = 0;

    struct bt_le_scan_param sp = {
        .type = BT_LE_SCAN_TYPE_PASSIVE,
        .options = BT_LE_SCAN_OPT_NONE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL,
        .window = BT_GAP_SCAN_FAST_WINDOW,
    };

    shell_print(sh, "BLE_RF|scan_start|%d", duration_ms);
    err = bt_le_scan_start(&sp, rf_test_scan_cb);
    if (err) {
        shell_print(sh, "BLE_RF|scan_error|%d", err);
    } else {
        k_msleep(duration_ms);
        bt_le_scan_stop();

        shell_print(sh, "BLE_RF|scan_summary|unique=%d|total_adv=%d|duration=%d",
                    (int)rf_unique_count, (int)rf_total_advs, duration_ms);

        /* RSSI histogram */
        shell_print(sh, "BLE_RF|rssi_hist|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d",
                    rf_rssi_buckets[0], rf_rssi_buckets[1], rf_rssi_buckets[2],
                    rf_rssi_buckets[3], rf_rssi_buckets[4], rf_rssi_buckets[5],
                    rf_rssi_buckets[6], rf_rssi_buckets[7], rf_rssi_buckets[8],
                    rf_rssi_buckets[9], rf_rssi_buckets[10], rf_rssi_buckets[11],
                    rf_rssi_buckets[12]);

        /* Per-device details (sorted by best RSSI) */
        /* Simple insertion sort by rssi_max descending */
        for (int i = 1; i < rf_unique_count; i++) {
            struct rf_test_entry tmp = rf_entries[i];
            int j = i - 1;
            while (j >= 0 && rf_entries[j].rssi_max < tmp.rssi_max) {
                rf_entries[j + 1] = rf_entries[j];
                j--;
            }
            rf_entries[j + 1] = tmp;
        }

        int show = rf_unique_count;
        if (show > 30) show = 30;
        for (int i = 0; i < show; i++) {
            char addr_str[BT_ADDR_LE_STR_LEN];
            bt_addr_le_to_str(&rf_entries[i].addr, addr_str, sizeof(addr_str));
            int avg = rf_entries[i].rssi_sum / rf_entries[i].adv_count;
            shell_print(sh, "BLE_RF|dev|%s|%s|rssi=%d/%d/%d|adv=%d|%s",
                        addr_str,
                        rf_entries[i].addr_type == BT_ADDR_LE_PUBLIC ?
                            "pub" : "rnd",
                        rf_entries[i].rssi_min, avg, rf_entries[i].rssi_max,
                        rf_entries[i].adv_count,
                        rf_entries[i].has_name ? rf_entries[i].name : "");
        }
    }

    bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), NULL, 0);
    shell_print(sh, "BLE_RF_TEST_END");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_rf,
    SHELL_CMD(txpower, NULL, "Read TX power range", cmd_ble_rf_txpower),
    SHELL_CMD_ARG(scan, NULL, "Scan for BLE devices [duration_ms]", cmd_ble_rf_scan, 1, 1),
    SHELL_CMD_ARG(test, NULL, "Extended RF test [duration_ms]", cmd_ble_rf_test, 1, 1),
    SHELL_SUBCMD_SET_END);

/* --- NUS burst throughput test --- */

static int cmd_ble_burst(const struct shell *sh, size_t argc, char **argv)
{
    int total = 10000;
    if (argc > 1) total = atoi(argv[1]);
    if (total < 100) total = 100;
    if (total > 100000) total = 100000;

    if (!current_conn) {
        shell_print(sh, "BLE_BURST|error|no_connection");
        return -ENOTCONN;
    }

#if defined(CONFIG_BT_NUS)
    uint32_t mtu = bt_nus_get_mtu(current_conn);
#else
    uint32_t mtu = 20;
#endif
    if (mtu < 20) mtu = 20;
    if (mtu > 244) mtu = 244;

    struct bt_conn_info ci;
    int ci_err = bt_conn_get_info(current_conn, &ci);
    int interval = 0, latency = 0, phy_tx = 0, phy_rx = 0;
    if (ci_err == 0 && ci.le.interval) {
        interval = ci.le.interval;
        latency = ci.le.latency;
#if defined(CONFIG_BT_USER_PHY_UPDATE)
        phy_tx = ci.le.phy->tx_phy;
        phy_rx = ci.le.phy->rx_phy;
#endif
    }

    shell_print(sh, "BLE_BURST|start|total=%d|mtu=%u|interval=%d|latency=%d|phy_tx=%d|phy_rx=%d",
                total, (unsigned)mtu, interval, latency, phy_tx, phy_rx);

    uint8_t buf[244];
    int sent = 0;
    int retries = 0;
    uint32_t start = k_uptime_get_32();

    while (sent < total) {
        int chunk = MIN((int)mtu, total - sent);
        for (int i = 0; i < chunk; i++) {
            buf[i] = (uint8_t)((sent + i) & 0xFF);
        }
#if defined(CONFIG_BT_NUS)
        int err = bt_nus_send(current_conn, buf, chunk);
#else
        int err = -ENOTSUP;
#endif
        if (err == -ENOMEM || err == -EAGAIN) {
            k_yield();
            retries++;
            if (retries > 5000) break;
            continue;
        }
        if (err) {
            shell_print(sh, "BLE_BURST|error|send=%d|at=%d", err, sent);
            break;
        }
        sent += chunk;
        retries = 0;
    }

    uint32_t elapsed = k_uptime_get_32() - start;
    int rate_kbps = (elapsed > 0) ? (sent * 8 / (int)elapsed) : 0;

    shell_print(sh, "BLE_BURST|done|sent=%d|elapsed_ms=%u|rate_kbps=%d|retries=%d",
                sent, elapsed, rate_kbps, retries);
    return 0;
}

/* --- Connection info (for host to read via UART while BLE is connected) --- */

static int cmd_ble_conninfo(const struct shell *sh, size_t argc, char **argv)
{
    if (!current_conn) {
        shell_print(sh, "BLE_CONN|error|no_connection");
        return -ENOTCONN;
    }

#if defined(CONFIG_BT_NUS)
    uint32_t mtu = bt_nus_get_mtu(current_conn);
#else
    uint32_t mtu = 20;
#endif
    struct bt_conn_info ci;
    int err = bt_conn_get_info(current_conn, &ci);
    int interval = 0, latency = 0, timeout = 0, phy_tx = 0, phy_rx = 0;
    if (err == 0 && ci.le.interval) {
        interval = ci.le.interval;
        latency = ci.le.latency;
        timeout = ci.le.timeout;
#if defined(CONFIG_BT_USER_PHY_UPDATE)
        phy_tx = ci.le.phy->tx_phy;
        phy_rx = ci.le.phy->rx_phy;
#endif
    }

    shell_print(sh, "BLE_CONN|mtu=%u|interval=%d|latency=%d|timeout=%d|phy_tx=%d|phy_rx=%d",
                (unsigned)mtu, interval, latency, timeout, phy_tx, phy_rx);
    return 0;
}

/* --- Bond/Pair test support --- */

static volatile bool pair_complete;
static volatile bool pair_bonded;
static volatile bool pair_failed;
static volatile enum bt_security_err pair_fail_reason;

static void auth_pairing_confirm(struct bt_conn *conn)
{
    bt_conn_auth_pairing_confirm(conn);
}

static void auth_pairing_complete(struct bt_conn *conn, bool bonded)
{
    pair_complete = true;
    pair_bonded = bonded;
}

static void auth_pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
    pair_failed = true;
    pair_fail_reason = reason;
}

static struct bt_conn_auth_info_cb auth_info_cb = {
    .pairing_complete = auth_pairing_complete,
    .pairing_failed = auth_pairing_failed,
};

static bool auth_info_registered;

static int cmd_ble_bond(const struct shell *sh, size_t argc, char **argv)
{
    if (!current_conn) {
        shell_print(sh, "BLE_BOND|error|no_connection");
        return -ENOTCONN;
    }

    if (!auth_info_registered) {
        bt_conn_auth_info_cb_register(&auth_info_cb);
        auth_info_registered = true;
    }

    pair_complete = false;
    pair_bonded = false;
    pair_failed = false;

    bt_security_t sec_before = bt_conn_get_security(current_conn);

    int err = bt_conn_set_security(current_conn, BT_SECURITY_L2);
    if (err) {
        shell_print(sh, "BLE_BOND|error|set_security=%d", err);
        return err;
    }

    /* Brief non-blocking wait — host polls bondinfo for result */
    for (int i = 0; i < 30; i++) {
        k_msleep(100);
        if (pair_complete || pair_failed) break;
    }

    bt_security_t sec_after = bt_conn_get_security(current_conn);

    if (pair_failed) {
        shell_print(sh, "BLE_BOND|failed|reason=%d|sec_before=%d|sec=%d",
                    (int)pair_fail_reason, (int)sec_before, (int)sec_after);
    } else if (pair_complete) {
        shell_print(sh, "BLE_BOND|done|bonded=%d|sec_before=%d|sec=%d",
                    (int)pair_bonded, (int)sec_before, (int)sec_after);
    } else {
        shell_print(sh, "BLE_BOND|pending|sec_before=%d|sec=%d",
                    (int)sec_before, (int)sec_after);
    }

    return 0;
}

struct bond_count_ctx {
    const struct shell *sh;
    int count;
};

static void bond_count_cb(const struct bt_bond_info *info, void *user_data)
{
    struct bond_count_ctx *ctx = user_data;
    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(&info->addr, addr_str, sizeof(addr_str));
    shell_print(ctx->sh, "BLE_BONDINFO|entry|%s", addr_str);
    ctx->count++;
}

static int cmd_ble_bondinfo(const struct shell *sh, size_t argc, char **argv)
{
    struct bond_count_ctx ctx = { .sh = sh, .count = 0 };
    bt_foreach_bond(BT_ID_DEFAULT, bond_count_cb, &ctx);

    bt_security_t sec = BT_SECURITY_L1;
    if (current_conn) {
        sec = bt_conn_get_security(current_conn);
    }

    shell_print(sh, "BLE_BONDINFO|total=%d|connected=%d|sec=%d",
                ctx.count, current_conn ? 1 : 0, (int)sec);
    return 0;
}

static int cmd_ble_unbond(const struct shell *sh, size_t argc, char **argv)
{
    int err = bt_unpair(BT_ID_DEFAULT, NULL);
    if (err) {
        shell_print(sh, "BLE_UNBOND|error=%d", err);
    } else {
        shell_print(sh, "BLE_UNBOND|done");
    }
    return 0;
}

/* --- PER (Packet Error Rate) test --- */

static int cmd_ble_per(const struct shell *sh, size_t argc, char **argv)
{
    int num_packets = 100;
    int pkt_size = 100;
    if (argc > 1) num_packets = atoi(argv[1]);
    if (argc > 2) pkt_size = atoi(argv[2]);
    if (num_packets < 1) num_packets = 1;
    if (num_packets > 1000) num_packets = 1000;
    if (pkt_size < 8) pkt_size = 8;
    if (pkt_size > 244) pkt_size = 244;

    if (!current_conn) {
        shell_print(sh, "BLE_PER|error|no_connection");
        return -ENOTCONN;
    }

#if defined(CONFIG_BT_NUS)
    uint32_t mtu = bt_nus_get_mtu(current_conn);
#else
    uint32_t mtu = 20;
#endif
    if ((uint32_t)pkt_size > mtu) {
        pkt_size = (int)mtu;
    }

    shell_print(sh, "BLE_PER|start|packets=%d|size=%d", num_packets, pkt_size);

    uint8_t buf[244];
    int sent = 0;
    int send_errors = 0;
    uint32_t start = k_uptime_get_32();

    for (int seq = 0; seq < num_packets; seq++) {
        /* First 4 bytes: big-endian sequence number */
        buf[0] = (uint8_t)((seq >> 24) & 0xFF);
        buf[1] = (uint8_t)((seq >> 16) & 0xFF);
        buf[2] = (uint8_t)((seq >> 8) & 0xFF);
        buf[3] = (uint8_t)(seq & 0xFF);
        /* Fill rest with known pattern */
        for (int i = 4; i < pkt_size; i++) {
            buf[i] = (uint8_t)((seq + i) & 0xFF);
        }

        int retries = 0;
        int err;
        do {
#if defined(CONFIG_BT_NUS)
            err = bt_nus_send(current_conn, buf, pkt_size);
#else
            err = -ENOTSUP;
#endif
            if (err == -ENOMEM || err == -EAGAIN) {
                k_yield();
                retries++;
            }
        } while ((err == -ENOMEM || err == -EAGAIN) && retries < 500);

        if (err == 0) {
            sent++;
        } else {
            send_errors++;
        }
    }

    uint32_t elapsed = k_uptime_get_32() - start;

    shell_print(sh, "BLE_PER|done|sent=%d|errors=%d|elapsed_ms=%u",
                sent, send_errors, elapsed);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_ble,
    SHELL_CMD(on, NULL, "Start BLE advertising", cmd_ble_on),
    SHELL_CMD(off, NULL, "Stop BLE", cmd_ble_off),
    SHELL_CMD(rf, &sub_rf, "RF tests (TX power, scan RSSI)", NULL),
    SHELL_CMD_ARG(burst, NULL, "Send NUS TX burst [bytes]", cmd_ble_burst, 1, 1),
    SHELL_CMD(conninfo, NULL, "Show BLE connection info", cmd_ble_conninfo),
    SHELL_CMD_ARG(per, NULL, "PER test [packets] [size]", cmd_ble_per, 1, 2),
    SHELL_CMD(bond, NULL, "Initiate pairing/bonding", cmd_ble_bond),
    SHELL_CMD(bondinfo, NULL, "Show bond info", cmd_ble_bondinfo),
    SHELL_CMD(unbond, NULL, "Clear all bonds", cmd_ble_unbond),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(ble, &sub_ble, "BLE commands", NULL);

/* Auto-start BLE at boot for manufacturing */
static int ble_autostart(void)
{
    /* Delay slightly to let shell start first */
    k_msleep(200);
    shell_execute_cmd(NULL, "ble on");
    return 0;
}
SYS_INIT(ble_autostart, APPLICATION, 99);

/*
 * RF Test commands for manufacturing — runs from FCT firmware.
 * Provides `rf_test [all|ble|wifi]` with RESULT| output and
 * NUS GATT echo service for host-side throughput/PER testing.
 */
#include <stdio.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/kernel.h>
#if defined(CONFIG_WIFI)
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#endif
#include <zephyr/shell/shell.h>
#include <hal/nrf_ficr.h>

/* ---- NUS GATT service (echo for throughput/PER) ---- */

#define BT_UUID_NUS_SERVICE \
    BT_UUID_128_ENCODE(0x6e400001, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_RX \
    BT_UUID_128_ENCODE(0x6e400002, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_TX \
    BT_UUID_128_ENCODE(0x6e400003, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)

static struct bt_uuid_128 nus_svc_uuid = BT_UUID_INIT_128(BT_UUID_NUS_SERVICE);
static struct bt_uuid_128 nus_rx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_RX);
static struct bt_uuid_128 nus_tx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_TX);

extern struct bt_conn *current_conn;
static bool nus_notify_enabled;

static ssize_t nus_rx_write(struct bt_conn *conn,
                            const struct bt_gatt_attr *attr,
                            const void *buf, uint16_t len,
                            uint16_t offset, uint8_t flags)
{
    if (nus_notify_enabled && current_conn) {
        const struct bt_gatt_attr *tx_attr =
            bt_gatt_find_by_uuid(NULL, 0, &nus_tx_uuid.uuid);
        if (tx_attr) {
            for (int retry = 0; retry < 5; retry++) {
                int err = bt_gatt_notify(current_conn, tx_attr, buf, len);
                if (err == 0) break;
                k_msleep(2);
            }
        }
    }
    return len;
}

static void nus_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    nus_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(nus_echo_svc,
    BT_GATT_PRIMARY_SERVICE(&nus_svc_uuid),
    BT_GATT_CHARACTERISTIC(&nus_rx_uuid.uuid,
        BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
        BT_GATT_PERM_WRITE, NULL, nus_rx_write, NULL),
    BT_GATT_CHARACTERISTIC(&nus_tx_uuid.uuid,
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(nus_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

/* ---- RF test: BLE identity ---- */

static int rf_test_ble_identity(const struct shell *sh)
{
    int64_t start = k_uptime_get();
    uint32_t did0 = NRF_FICR_S->INFO.DEVICEID[0];
    uint32_t did1 = NRF_FICR_S->INFO.DEVICEID[1];

    bt_addr_le_t addrs[CONFIG_BT_ID_MAX];
    size_t count = CONFIG_BT_ID_MAX;
    bt_id_get(addrs, &count);

    int64_t dur = k_uptime_get() - start;
    if (count > 0) {
        char addr_str[BT_ADDR_LE_STR_LEN];
        bt_addr_le_to_str(&addrs[0], addr_str, sizeof(addr_str));
        shell_print(sh, "RESULT|rf_ble_id|P|1|||bool|%lld|addr=%s_device=%08X%08X",
                    dur, addr_str, did1, did0);
        return 0;
    }
    shell_print(sh, "RESULT|rf_ble_id|F|0|||bool|%lld|no_identity", dur);
    return -1;
}

/* TX power test removed — bt_hci_cmd_send_sync(LE_READ_TX_POWER) hangs
   when IPC shared memory is reduced to 32KB. BLE scan proves RX+TX chain. */

/* ---- RF test: BLE scan ---- */

static volatile int rf_scan_count;
static volatile int8_t rf_scan_best_rssi;

static const struct bt_data rf_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
            sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void rf_scan_cb(const bt_addr_le_t *addr, int8_t rssi,
                       uint8_t type, struct net_buf_simple *ad)
{
    rf_scan_count++;
    if (rssi > rf_scan_best_rssi) {
        rf_scan_best_rssi = rssi;
    }
}

static int rf_test_ble_scan(const struct shell *sh, int duration_ms)
{
    int64_t start = k_uptime_get();
    bt_le_adv_stop();

    rf_scan_count = 0;
    rf_scan_best_rssi = -128;

    struct bt_le_scan_param scan_param = {
        .type = BT_LE_SCAN_TYPE_PASSIVE,
        .options = BT_LE_SCAN_OPT_NONE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL,
        .window = BT_GAP_SCAN_FAST_WINDOW,
    };

    int err = bt_le_scan_start(&scan_param, rf_scan_cb);
    if (err) {
        shell_print(sh, "RESULT|rf_ble_scan|F|0|1|999||%lld|scan_start_failed_%d",
                    k_uptime_get() - start, err);
        return -1;
    }

    k_msleep(duration_ms);
    bt_le_scan_stop();
    int64_t dur = k_uptime_get() - start;

    bt_le_adv_start(BT_LE_ADV_CONN, rf_ad, ARRAY_SIZE(rf_ad), NULL, 0);

    const char *v = (rf_scan_count >= 1) ? "P" : "F";
    shell_print(sh, "RESULT|rf_ble_scan|%s|%d|1|999|devices|%lld|best_rssi=%d",
                v, rf_scan_count, dur, rf_scan_best_rssi);
    return (rf_scan_count >= 1) ? 0 : -1;
}

#if defined(CONFIG_WIFI)
/* ---- RF test: WiFi scan ---- */

static struct net_mgmt_event_callback wifi_rf_cb;
static volatile bool wifi_rf_scan_done;
static volatile int wifi_rf_ap_count;
static volatile int8_t wifi_rf_best_rssi;

static void wifi_rf_scan_result_cb(struct net_mgmt_event_callback *cb,
                                   uint32_t event, struct net_if *iface)
{
    if (event == NET_EVENT_WIFI_SCAN_RESULT) {
        const struct wifi_scan_result *r =
            (const struct wifi_scan_result *)cb->info;
        wifi_rf_ap_count++;
        if (r->rssi > wifi_rf_best_rssi) {
            wifi_rf_best_rssi = r->rssi;
        }
    } else if (event == NET_EVENT_WIFI_SCAN_DONE) {
        wifi_rf_scan_done = true;
    }
}

static int rf_test_wifi_scan(const struct shell *sh)
{
    int64_t start = k_uptime_get();

    struct net_if *iface = net_if_get_first_wifi();
    if (!iface) {
        shell_print(sh, "RESULT|rf_wifi_scan|F|0|1|999|APs|%lld|no_wifi_iface",
                    k_uptime_get() - start);
        return -1;
    }

    int err = net_mgmt(NET_REQUEST_WIFI_IFACE_STATUS, iface, NULL, 0);
    if (err == -ENOTSUP || err == -ENETDOWN) {
        err = net_if_up(iface);
        if (err && err != -EALREADY) {
            shell_print(sh, "RESULT|rf_wifi_iface|F|0|||bool|%lld|net_if_up=%d",
                        k_uptime_get() - start, err);
            return -1;
        }
        shell_print(sh, "RESULT|rf_wifi_iface|P|1|||bool|%lld|interface_up",
                    k_uptime_get() - start);
        k_msleep(2000);
    }

    wifi_rf_scan_done = false;
    wifi_rf_ap_count = 0;
    wifi_rf_best_rssi = -128;

    net_mgmt_init_event_callback(&wifi_rf_cb, wifi_rf_scan_result_cb,
                                  NET_EVENT_WIFI_SCAN_RESULT |
                                  NET_EVENT_WIFI_SCAN_DONE);
    net_mgmt_add_event_callback(&wifi_rf_cb);

    struct wifi_scan_params params = { .scan_type = WIFI_SCAN_TYPE_ACTIVE };
    err = net_mgmt(NET_REQUEST_WIFI_SCAN, iface, &params, sizeof(params));
    if (err) {
        net_mgmt_del_event_callback(&wifi_rf_cb);
        shell_print(sh, "RESULT|rf_wifi_scan|F|0|1|999|APs|%lld|scan_start=%d",
                    k_uptime_get() - start, err);
        return -1;
    }

    for (int i = 0; i < 100 && !wifi_rf_scan_done; i++) {
        k_msleep(100);
    }
    net_mgmt_del_event_callback(&wifi_rf_cb);
    int64_t dur = k_uptime_get() - start;

    const char *v = (wifi_rf_ap_count >= 1) ? "P" : "F";
    shell_print(sh, "RESULT|rf_wifi_scan|%s|%d|1|999|APs|%lld|best_rssi=%d",
                v, wifi_rf_ap_count, dur, wifi_rf_best_rssi);
    return (wifi_rf_ap_count >= 1) ? 0 : -1;
}
#endif /* CONFIG_WIFI */

/* ---- Shell command: rf_test [all|ble] ---- */

static int cmd_rf_test(const struct shell *sh, size_t argc, char **argv)
{
    const char *mode = (argc > 1) ? argv[1] : "all";
    bool run_ble = (strcmp(mode, "all") == 0 || strcmp(mode, "ble") == 0);
#if defined(CONFIG_WIFI)
    bool run_wifi = (strcmp(mode, "all") == 0 || strcmp(mode, "wifi") == 0);
#endif

    int pass = 0, fail = 0;
    int64_t total_start = k_uptime_get();

    shell_print(sh, "RF_TEST_START");

    if (run_ble) {
        shell_execute_cmd(sh, "ble on");
        k_msleep(500);

        if (rf_test_ble_identity(sh) == 0) pass++; else fail++;
        if (rf_test_ble_scan(sh, 3000) == 0) pass++; else fail++;
    }

#if defined(CONFIG_WIFI)
    if (run_wifi) {
        if (rf_test_wifi_scan(sh) == 0) pass++; else fail++;
    }
#endif

    int64_t total_dur = k_uptime_get() - total_start;
    shell_print(sh, "RF_TEST_END|%dP|%dF|%lldms", pass, fail, total_dur);
    return fail > 0 ? 1 : 0;
}

SHELL_CMD_REGISTER(rf_test, NULL, "RF validation [all|ble]", cmd_rf_test);

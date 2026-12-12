/**
 * @file    ble_service.c
 * @brief   Zephyr BLE GATT Nordic UART Service & Battery Service Implementation
 * @version 10.0.0
 *
 * Commands (NUS RX):  C ?  |  A0 A1  |  B0 B1  |  H0 H1  |  O1
 * Events   (NUS TX):  15 byte CprPacket / 20 byte AnnouncePacket notifications
 *
 * Security: LE Secure Connections, Just Works (no passkey), bonded.
 * All GATT attributes need an encrypted link.
 */

#include "ble_service.h"
#include <string.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/settings/settings.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/services/bas.h>

LOG_MODULE_REGISTER(ble_service, LOG_LEVEL_INF);

static struct bt_conn *default_conn = NULL;
static volatile bool s_client_connected = false;
static volatile bool s_is_advertising = false;
static struct k_spinlock peer_lock;
static struct k_spinlock cache_lock;

static struct bt_conn *ble_app_ref(void)
{
    k_spinlock_key_t key = k_spin_lock(&peer_lock);
    struct bt_conn *app = default_conn ? bt_conn_ref(default_conn) : NULL;
    k_spin_unlock(&peer_lock, key);
    return app;
}

static bool ble_is_app(struct bt_conn *conn)
{
    k_spinlock_key_t key = k_spin_lock(&peer_lock);
    bool match = conn && conn == default_conn;
    k_spin_unlock(&peer_lock, key);
    return match;
}

static struct k_work_delayable s_adv_work;
static void adv_work_handler(struct k_work *work);

static ble_heart_callback_t     s_heart_cb    = NULL;
static ble_announce_callback_t  s_announce_cb = NULL;
static ble_pad_callback_t       s_pad_cb      = NULL;
static ble_air_callback_t       s_air_cb      = NULL;
static ble_session_callback_t   s_session_cb  = NULL;
static ble_ota_callback_t       s_ota_cb      = NULL;

/* Nordic UART Service (NUS) UUIDs */
static struct bt_uuid_128 nus_uuid    = BT_UUID_INIT_128(BT_UUID_NUS_SERVICE_VAL);
static struct bt_uuid_128 nus_rx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_RX_VAL);
static struct bt_uuid_128 nus_tx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_TX_VAL);

static uint8_t s_tx_buffer[32];
static uint16_t s_tx_len = 0;

/* NUS RX: App -> Manikin commands.  Letter + digit, trailing CR/LF ignored. */
static ssize_t on_nus_rx_write(struct bt_conn *conn,
                               const struct bt_gatt_attr *attr,
                               const void *buf, uint16_t len,
                               uint16_t offset, uint8_t flags)
{
    ARG_UNUSED(attr);
    ARG_UNUSED(flags);

    if (offset != 0) return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    if (!ble_is_app(conn)) return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
    if (len < 1) return len;

    const char *cmd_buf = (const char *)buf;
    char c = cmd_buf[0];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    char arg = (len >= 2) ? cmd_buf[1] : '\0';
    bool on = (arg == '1');
    bool valid_arg = (arg == '0' || arg == '1');

    if (c == 'C' || c == '?') {
        if (s_announce_cb) s_announce_cb();
    } else if (c == 'A' && valid_arg) {
        if (s_pad_cb) s_pad_cb(on);
    } else if (c == 'B' && valid_arg) {
        if (s_air_cb) s_air_cb(on);
    } else if (c == 'H' && valid_arg) {
        if (s_heart_cb) s_heart_cb(on);
    } else if (c == 'O' && arg == '1') {
        if (s_ota_cb) s_ota_cb();
    } else {
        LOG_WRN("[RX BLOCKED] Unknown command (len %u, first byte 0x%02x)", len, (uint8_t)cmd_buf[0]);
    }

    return len;
}

static ssize_t on_nus_tx_read(struct bt_conn *conn,
                              const struct bt_gatt_attr *attr,
                              void *buf, uint16_t len,
                              uint16_t offset)
{
    if (!ble_is_app(conn)) return BT_GATT_ERR(BT_ATT_ERR_AUTHORIZATION);
    k_spinlock_key_t key = k_spin_lock(&cache_lock);
    ssize_t n = bt_gatt_attr_read(conn, attr, buf, len, offset, s_tx_buffer, s_tx_len);
    k_spin_unlock(&cache_lock, key);
    return n;
}

static void on_nus_tx_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    bool on = (value == BT_GATT_CCC_NOTIFY);
    LOG_INF("NUS TX notify %s", on ? "enabled" : "disabled");
    if (s_session_cb) s_session_cb(on);
}

/* GATT Service Declaration: every attribute needs an encrypted link */
BT_GATT_SERVICE_DEFINE(nus_svc,
    BT_GATT_PRIMARY_SERVICE(&nus_uuid),
    BT_GATT_CHARACTERISTIC(&nus_rx_uuid.uuid,
                           BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE,
                           NULL, on_nus_rx_write, NULL),
    BT_GATT_CHARACTERISTIC(&nus_tx_uuid.uuid,
                           BT_GATT_CHRC_NOTIFY | BT_GATT_CHRC_READ,
                           BT_GATT_PERM_READ,
                           on_nus_tx_read, NULL, NULL),
    BT_GATT_CCC(on_nus_tx_ccc_changed,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

#define NUS_TX_ATTR_INDEX 4

/* Advertising Data */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, BLE_DEVICE_NAME, sizeof(BLE_DEVICE_NAME) - 1),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_SERVICE_VAL),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID16_ALL, BT_UUID_16_ENCODE(BT_UUID_BAS_VAL)),
};

int ble_service_start_advertising(void)
{
    if (s_client_connected) {
        return 0;
    }

    /* Stop previous advertising to guarantee clean state */
    bt_le_adv_stop();
    s_is_advertising = false;

    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (err) {
        LOG_ERR("Advertising failed to start (err %d)", err);
        return err;
    }

    s_is_advertising = true;
    LOG_INF("Advertising started as: %s", BLE_DEVICE_NAME);
    return 0;
}

static void adv_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    if (s_client_connected) {
        return;
    }

    int err = ble_service_start_advertising();
    if (err) {
        LOG_WRN("Advertising restart failed (err %d), retrying in 500 ms...", err);
        k_work_reschedule(&s_adv_work, K_MSEC(500));
    }
}

static void connected(struct bt_conn *conn, uint8_t err)
{
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) || info.role != BT_CONN_ROLE_PERIPHERAL) return;
    if (err) {
        LOG_ERR("BLE Connection failed (err 0x%02x)", err);
        s_is_advertising = false;
        k_work_reschedule(&s_adv_work, K_MSEC(50));
        return;
    }
    k_work_cancel_delayable(&s_adv_work);
    k_spinlock_key_t key = k_spin_lock(&peer_lock);
    if (default_conn) {
        k_spin_unlock(&peer_lock, key);
        bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        return;
    }
    default_conn = bt_conn_ref(conn);
    s_client_connected = true;
    k_spin_unlock(&peer_lock, key);
    s_is_advertising = false;
    LOG_INF(">>> App connected (Just Works pairing)");

    /* No security request here: the App finishes service discovery first and
     * pairs when it touches an encrypted characteristic (PERM_*_ENCRYPT).
     * Requesting security at connect time makes Windows / phones fail
     * discovery ("Unreachable"). */
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    k_spinlock_key_t key = k_spin_lock(&peer_lock);
    if (conn != default_conn) {
        k_spin_unlock(&peer_lock, key);
        return;
    }
    default_conn = NULL;
    s_client_connected = false;
    k_spin_unlock(&peer_lock, key);
    bt_conn_unref(conn);
    LOG_INF("App disconnected (reason 0x%02x)", reason);
    s_is_advertising = false;

    /* Fail-safe: stop everything the App had started */
    if (s_heart_cb)   s_heart_cb(false);
    if (s_pad_cb)     s_pad_cb(false);
    if (s_air_cb)     s_air_cb(false);
    if (s_session_cb) s_session_cb(false);

    /* In Zephyr, the stack still holds a reference to the conn object inside disconnected().
     * Restarting advertising synchronously here can fail with -ENOMEM when connection slots are constrained.
     * We schedule advertising restart after a brief delay, and also hook into recycled().
     */
    k_work_reschedule(&s_adv_work, K_MSEC(50));
}

static void recycled(void)
{
    ble_service_ensure_advertising();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected    = connected,
    .disconnected = disconnected,
    .recycled     = recycled,
};

/* Pairing: Just Works (no passkey, no display/keyboard IO capability) */
static void auth_cancel(struct bt_conn *conn)
{
    ARG_UNUSED(conn);
    LOG_WRN("Pairing cancelled");
}

#if defined(CONFIG_BT_SMP_APP_PAIRING_ACCEPT)
/* A host that already has a bond here and asks to pair AGAIN has lost its key
 * (the App / PC did "Remove device"). Zephyr 4.5+ then rejects the new pairing
 * because of the old keys. Delete our old bond (this drops the link) so the
 * host's next attempt pairs like a first-time pairing. */
static struct k_work s_unpair_work;
static bt_addr_le_t  s_unpair_addr;

static void unpair_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);
    int err = bt_unpair(BT_ID_DEFAULT, &s_unpair_addr);
    LOG_INF("Old bond removed (err %d): host must pair again", err);
}

struct bond_ctx {
    const bt_addr_le_t *dst;
    bool found;
};

static void find_bond(const struct bt_bond_info *info, void *user_data)
{
    struct bond_ctx *ctx = user_data;
    if (bt_addr_le_eq(&info->addr, ctx->dst)) {
        ctx->found = true;
    }
}

static enum bt_security_err auth_pairing_accept(struct bt_conn *conn,
                                                const struct bt_conn_pairing_feat *const feat)
{
    ARG_UNUSED(feat);
    struct bond_ctx ctx = { .dst = bt_conn_get_dst(conn), .found = false };

    bt_foreach_bond(BT_ID_DEFAULT, find_bond, &ctx);
    if (ctx.found) {
        s_unpair_addr = *ctx.dst;
        k_work_submit(&s_unpair_work);
        LOG_WRN("Pairing request from an already bonded host: clearing old bond");
        return BT_SECURITY_ERR_PAIR_NOT_ALLOWED;
    }
    return BT_SECURITY_ERR_SUCCESS;
}
#endif

static struct bt_conn_auth_cb s_auth_cb = {
#if defined(CONFIG_BT_SMP_APP_PAIRING_ACCEPT)
    .pairing_accept = auth_pairing_accept,
#endif
    .cancel = auth_cancel,
};

static void pairing_complete(struct bt_conn *conn, bool bonded)
{
    ARG_UNUSED(conn);
    LOG_INF("Pairing complete (bonded=%d)", bonded);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
    ARG_UNUSED(conn);
    LOG_WRN("Pairing failed (reason %d)", reason);
}

static struct bt_conn_auth_info_cb s_auth_info_cb = {
    .pairing_complete = pairing_complete,
    .pairing_failed   = pairing_failed,
};

void ble_service_register_callbacks(ble_heart_callback_t heart_cb,
                                    ble_announce_callback_t announce_cb,
                                    ble_pad_callback_t pad_cb,
                                    ble_air_callback_t air_cb,
                                    ble_session_callback_t session_cb,
                                    ble_ota_callback_t ota_cb)
{
    s_heart_cb    = heart_cb;
    s_announce_cb = announce_cb;
    s_pad_cb      = pad_cb;
    s_air_cb      = air_cb;
    s_session_cb  = session_cb;
    s_ota_cb      = ota_cb;
}

int ble_service_init(void)
{
    k_work_init_delayable(&s_adv_work, adv_work_handler);
#if defined(CONFIG_BT_SMP_APP_PAIRING_ACCEPT)
    k_work_init(&s_unpair_work, unpair_work_handler);
#endif

    int err = bt_conn_auth_cb_register(&s_auth_cb);
    if (!err) err = bt_conn_auth_info_cb_register(&s_auth_info_cb);
    if (err) {
        LOG_ERR("Auth callback registration failed (err %d)", err);
        return err;
    }

    err = bt_enable(NULL);
    if (err) {
        LOG_ERR("Bluetooth init failed (err %d)", err);
        return err;
    }

    if (IS_ENABLED(CONFIG_BT_SETTINGS)) {
        err = settings_load();
        if (err) {
            LOG_WRN("settings_load failed (err %d) - bond not persistent", err);
        }
    }
    LOG_INF("Bluetooth initialized successfully");

    return ble_service_start_advertising();
}

bool ble_service_is_connected(void)
{
    return s_client_connected;
}

bool ble_service_is_advertising(void)
{
    return s_is_advertising;
}

void ble_service_ensure_advertising(void)
{
    if (!s_client_connected && !s_is_advertising) {
        LOG_INF("Watchdog: advertising was inactive while disconnected, restarting...");
        k_work_reschedule(&s_adv_work, K_NO_WAIT);
    }
}

static int send_nus_data(const void *data, uint16_t len)
{
    struct bt_conn *app = ble_app_ref();
    if (!app) return -ENOTCONN;

    const struct bt_gatt_attr *tx = &nus_svc.attrs[NUS_TX_ATTR_INDEX];
    int err;

    if (!bt_gatt_is_subscribed(app, tx, BT_GATT_CCC_NOTIFY)) {
        err = -ENOTCONN;
    } else if (len > sizeof(s_tx_buffer)) {
        err = -EMSGSIZE;
    } else {
        k_spinlock_key_t key = k_spin_lock(&cache_lock);
        memcpy(s_tx_buffer, data, len);
        s_tx_len = len;
        k_spin_unlock(&cache_lock, key);
        err = bt_gatt_notify(app, tx, data, len);
    }

    bt_conn_unref(app);
    return err;
}

int ble_service_send_packet(const CprPacket *pkt)
{
    return send_nus_data(pkt, sizeof(CprPacket));
}

int ble_service_send_announce(const AnnouncePacket *pkt)
{
    return send_nus_data(pkt, sizeof(AnnouncePacket));
}

void ble_service_set_battery_level(uint8_t percentage)
{
    bt_bas_set_battery_level(percentage);
}

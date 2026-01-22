#include "ble.h"

#include <assert.h>
#include <string.h>

#include "control.h"
#include "imu.h"
#include "motor.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "state.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "modlog/modlog.h"

// Nordic UART Service UUIDs (preferred by nRF Connect for TX/RX testing)
static const ble_uuid128_t NUS_SERVICE_UUID =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
static const ble_uuid128_t NUS_RX_UUID =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
static const ble_uuid128_t NUS_TX_UUID =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);

static void bleprph_advertise(void);

void check_connection_alive(void) {
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
    struct ble_gap_conn_desc desc;
    int rc = ble_gap_conn_find(conn_handle, &desc);
    uint64_t nowMs = esp_timer_get_time() / 1000;

    if (rc == 0) {
        deviceConnected = true;
        conn_miss_cnt = 0;
        lastActivityMs = nowMs;
        return;
    }

    // Faster watchdog: at most ~1.5s + 2 consecutive misses
    conn_miss_cnt++;
    if (nowMs <= lastActivityMs + 1500 && conn_miss_cnt < 2) {
        return;
    }

    deviceConnected = false;
    stopRequested = true;
    conn_handle = BLE_HS_CONN_HANDLE_NONE;
    conn_miss_cnt = 0;
    stop_all();
    reset_angle();
    ensure_advertising();
}

void nus_notify(const uint8_t *data, uint16_t len) {
    if (!deviceConnected) return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) return;
    int rc = ble_gatts_notify_custom(conn_handle, nus_tx_handle, om);
    (void)rc;
}

static int gatt_svr_chr_access(uint16_t conn_handle_in, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg) {
    (void)conn_handle_in;
    (void)arg;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        return os_mbuf_append(ctxt->om, "OK", 2) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        if (attr_handle != nus_rx_handle) return BLE_ATT_ERR_UNLIKELY;

        char val[64];
        int len = OS_MBUF_PKTLEN(ctxt->om);
        if (len <= 0 || len >= (int)sizeof(val)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        os_mbuf_copydata(ctxt->om, 0, len, val);
        val[len] = '\0';

        if (strcmp(val, "RC") == 0) { currentMode = MODE_RC; stopRequested = false; reset_angle(); }
        else if (strcmp(val, "PR") == 0) { currentMode = MODE_PROG; stopRequested = false; reset_angle(); }
        else if (currentMode == MODE_RC) {
            char cmd = val[0];
            int spd = extract_speed(val, 220);
            if (cmd == 'F' || cmd == 'B' || cmd == 'S') {
                rc_set_motion(cmd, spd);
            } else if (cmd == 'R') {
                rc_set_motion('S', 0);
                motor_control_soft(-spd, spd + 15);
            } else if (cmd == 'L') {
                rc_set_motion('S', 0);
                motor_control_soft(spd + 15, -spd);
            }
        } else {
            execute_program(val);
        }

        lastActivityMs = esp_timer_get_time() / 1000;
        nus_notify((const uint8_t *)"OK", 2);
        return 0;
    }
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &NUS_SERVICE_UUID.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &NUS_RX_UUID.u,
                .access_cb = gatt_svr_chr_access,
                .val_handle = &nus_rx_handle,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &NUS_TX_UUID.u,
                .access_cb = gatt_svr_chr_access,
                .val_handle = &nus_tx_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_READ,
            },
            {0},
        },
    },
    {0},
};

static int gatt_svr_init(void) {
    int rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) return rc;
    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    return rc;
}

static void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {
    char buf[BLE_UUID_STR_LEN];
    switch (ctxt->op) {
    case BLE_GATT_REGISTER_OP_SVC:
        MODLOG_DFLT(DEBUG, "registered service %s handle=%d\n", ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf), ctxt->svc.handle);
        break;
    case BLE_GATT_REGISTER_OP_CHR:
        MODLOG_DFLT(DEBUG, "registered characteristic %s def_handle=%d val_handle=%d\n", ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf), ctxt->chr.def_handle, ctxt->chr.val_handle);
        break;
    case BLE_GATT_REGISTER_OP_DSC:
        MODLOG_DFLT(DEBUG, "registered descriptor %s handle=%d\n", ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf), ctxt->dsc.handle);
        break;
    default:
        break;
    }
}

static int bleprph_gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            conn_handle = event->connect.conn_handle;
            deviceConnected = true;
            stopRequested = false;
            ble_gap_adv_stop();
            lastActivityMs = esp_timer_get_time() / 1000;
            struct ble_gap_upd_params params = {
                .itvl_min = 24,
                .itvl_max = 40,
                .latency = 0,
                .supervision_timeout = 200,
                .min_ce_len = 0,
                .max_ce_len = 0,
            };
            ble_gap_update_params(conn_handle, &params);
        } else {
            bleprph_advertise();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        conn_handle = BLE_HS_CONN_HANDLE_NONE;
        deviceConnected = false;
        stopRequested = true;
        currentMode = MODE_RC;
        stop_all();
        reset_angle();
        bleprph_advertise();
        return 0;
    default:
        return 0;
    }
}

static void bleprph_advertise(void) {
    static const char name[] = "ESP32-C6-NUS";

    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = (ble_uuid128_t *)&NUS_SERVICE_UUID;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        return;
    }

    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.name = (uint8_t *)name;
    rsp.name_len = strlen(name);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        return;
    }
    ble_gap_adv_stop();
    struct ble_gap_adv_params adv;
    memset(&adv, 0, sizeof(adv));
    adv.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv, bleprph_gap_event, NULL);
    (void)rc;
}

void ensure_advertising(void) {
    if (deviceConnected) return;
    if (ble_gap_adv_active()) return;
    bleprph_advertise();
}

static void bleprph_on_reset(int reason) {
    (void)reason;
}

static void bleprph_on_sync(void) {
    int rc = ble_hs_util_ensure_addr(0);
    assert(rc == 0);
    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    assert(rc == 0);
    rc = ble_svc_gap_device_name_set("ESP32-C6-NUS");
    assert(rc == 0);
    bleprph_advertise();
}

void ble_store_config_init(void);

static void nimble_host_config_init(void) {
    ble_hs_cfg.reset_cb = bleprph_on_reset;
    ble_hs_cfg.sync_cb = bleprph_on_sync;
    ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_store_config_init();
}

static void bleprph_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_stack_init(void) {
    nimble_host_config_init();
    nimble_port_init();
    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = gatt_svr_init();
    assert(rc == 0);
    nimble_port_freertos_init(bleprph_host_task);
}

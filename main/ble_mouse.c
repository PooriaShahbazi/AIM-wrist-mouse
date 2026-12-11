#include "ble_mouse.h"

#include <string.h>

#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* Provided by NimBLE's config store; not exposed in a public header. */
void ble_store_config_init(void);

static const char *TAG = "ble_mouse";

#define APPEARANCE_HID_MOUSE 0x03C2
#define REPORT_ID_MOUSE      1

/* ------------------------------------------------------------------ */
/* HID report descriptor: 5 buttons, X, Y, wheel (all relative int8)  */
/* ------------------------------------------------------------------ */
static const uint8_t s_report_map[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop)        */
    0x09, 0x02,       /* Usage (Mouse)                       */
    0xA1, 0x01,       /* Collection (Application)            */
    0x85, REPORT_ID_MOUSE, /* Report ID                       */
    0x09, 0x01,       /*   Usage (Pointer)                   */
    0xA1, 0x00,       /*   Collection (Physical)             */
    0x05, 0x09,       /*     Usage Page (Buttons)            */
    0x19, 0x01,       /*     Usage Minimum (1)               */
    0x29, 0x05,       /*     Usage Maximum (5)               */
    0x15, 0x00,       /*     Logical Minimum (0)             */
    0x25, 0x01,       /*     Logical Maximum (1)             */
    0x95, 0x05,       /*     Report Count (5)                */
    0x75, 0x01,       /*     Report Size (1)                 */
    0x81, 0x02,       /*     Input (Data, Var, Abs)          */
    0x95, 0x01,       /*     Report Count (1)                */
    0x75, 0x03,       /*     Report Size (3)                 */
    0x81, 0x03,       /*     Input (Const) padding           */
    0x05, 0x01,       /*     Usage Page (Generic Desktop)    */
    0x09, 0x30,       /*     Usage (X)                       */
    0x09, 0x31,       /*     Usage (Y)                       */
    0x09, 0x38,       /*     Usage (Wheel)                   */
    0x15, 0x81,       /*     Logical Minimum (-127)          */
    0x25, 0x7F,       /*     Logical Maximum (127)           */
    0x75, 0x08,       /*     Report Size (8)                 */
    0x95, 0x03,       /*     Report Count (3)                */
    0x81, 0x06,       /*     Input (Data, Var, Rel)          */
    0xC0,             /*   End Collection                    */
    0xC0,             /* End Collection                      */
};

/* bcdHID 1.11, country 0, flags: remote wake + normally connectable */
static const uint8_t s_hid_info[4] = { 0x11, 0x01, 0x00, 0x03 };

/* PnP ID: source USB-IF, VID 0x303A (Espressif), PID 0x8A1A, ver 1.0.0 */
static const uint8_t s_pnp_id[7] = { 0x02, 0x3A, 0x30, 0x1A, 0x8A, 0x00, 0x01 };

static const char s_manufacturer[] = "Pooria Shahbazi";

/* ------------------------------------------------------------------ */
/* State                                                              */
/* ------------------------------------------------------------------ */
static uint8_t  s_own_addr_type;
static volatile uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static volatile bool s_encrypted;
static volatile bool s_report_notify;
static volatile bool s_batt_notify;

static uint16_t s_report_handle;
static uint16_t s_batt_handle;

static uint8_t s_last_report[4];
static uint8_t s_battery = 100;
static uint8_t s_protocol_mode = 1; /* 1 = report protocol */

static void advertise(void);

/* ------------------------------------------------------------------ */
/* GATT                                                               */
/* ------------------------------------------------------------------ */
enum {
    ATT_MANUFACTURER,
    ATT_PNP_ID,
    ATT_BATTERY,
    ATT_HID_INFO,
    ATT_REPORT_MAP,
    ATT_HID_CONTROL,
    ATT_PROTOCOL_MODE,
    ATT_REPORT,
    ATT_REPORT_REF,
};

static int gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    int rc = 0;

    switch ((int)(intptr_t)arg) {
    case ATT_MANUFACTURER:
        rc = os_mbuf_append(ctxt->om, s_manufacturer, strlen(s_manufacturer));
        break;
    case ATT_PNP_ID:
        rc = os_mbuf_append(ctxt->om, s_pnp_id, sizeof(s_pnp_id));
        break;
    case ATT_BATTERY:
        rc = os_mbuf_append(ctxt->om, &s_battery, 1);
        break;
    case ATT_HID_INFO:
        rc = os_mbuf_append(ctxt->om, s_hid_info, sizeof(s_hid_info));
        break;
    case ATT_REPORT_MAP:
        rc = os_mbuf_append(ctxt->om, s_report_map, sizeof(s_report_map));
        break;
    case ATT_HID_CONTROL:
        /* 0 = suspend, 1 = exit suspend. Nothing to do for now. */
        return 0;
    case ATT_PROTOCOL_MODE:
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            uint16_t len = 0;
            uint8_t mode = 1;
            ble_hs_mbuf_to_flat(ctxt->om, &mode, 1, &len);
            if (len == 1 && mode <= 1) {
                s_protocol_mode = mode;
            }
            return 0;
        }
        rc = os_mbuf_append(ctxt->om, &s_protocol_mode, 1);
        break;
    case ATT_REPORT:
        rc = os_mbuf_append(ctxt->om, s_last_report, sizeof(s_last_report));
        break;
    case ATT_REPORT_REF: {
        static const uint8_t ref[2] = { REPORT_ID_MOUSE, 0x01 /* input */ };
        rc = os_mbuf_append(ctxt->om, ref, sizeof(ref));
        break;
    }
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

#define ARG(x) ((void *)(intptr_t)(x))

static const struct ble_gatt_svc_def s_services[] = {
    {   /* Device Information */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180A),
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = BLE_UUID16_DECLARE(0x2A29), .access_cb = gatt_access,
              .arg = ARG(ATT_MANUFACTURER), .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A50), .access_cb = gatt_access,
              .arg = ARG(ATT_PNP_ID), .flags = BLE_GATT_CHR_F_READ },
            { 0 },
        },
    },
    {   /* Battery */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180F),
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = BLE_UUID16_DECLARE(0x2A19), .access_cb = gatt_access,
              .arg = ARG(ATT_BATTERY), .val_handle = &s_batt_handle,
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY },
            { 0 },
        },
    },
    {   /* Human Interface Device */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x1812),
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = BLE_UUID16_DECLARE(0x2A4A), .access_cb = gatt_access,
              .arg = ARG(ATT_HID_INFO), .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A4B), .access_cb = gatt_access,
              .arg = ARG(ATT_REPORT_MAP),
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC },
            { .uuid = BLE_UUID16_DECLARE(0x2A4C), .access_cb = gatt_access,
              .arg = ARG(ATT_HID_CONTROL), .flags = BLE_GATT_CHR_F_WRITE_NO_RSP },
            { .uuid = BLE_UUID16_DECLARE(0x2A4E), .access_cb = gatt_access,
              .arg = ARG(ATT_PROTOCOL_MODE),
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE_NO_RSP },
            { .uuid = BLE_UUID16_DECLARE(0x2A4D), .access_cb = gatt_access,
              .arg = ARG(ATT_REPORT), .val_handle = &s_report_handle,
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
              .descriptors = (struct ble_gatt_dsc_def[]) {
                  { .uuid = BLE_UUID16_DECLARE(0x2908), /* Report Reference */
                    .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
                    .access_cb = gatt_access, .arg = ARG(ATT_REPORT_REF) },
                  { 0 },
              } },
            { 0 },
        },
    },
    { 0 },
};

/* ------------------------------------------------------------------ */
/* GAP                                                                */
/* ------------------------------------------------------------------ */
static void request_fast_connection(uint16_t conn)
{
    /* 7.5–15 ms interval: smooth cursor. Hosts may pick something else. */
    struct ble_gap_upd_params p = {
        .itvl_min = 6,               /* x 1.25 ms */
        .itvl_max = 12,
        .latency = 0,
        .supervision_timeout = 400,  /* x 10 ms   */
        .min_ce_len = 0,
        .max_ce_len = 0,
    };
    int rc = ble_gap_update_params(conn, &p);
    if (rc != 0) {
        ESP_LOGD(TAG, "conn param update rc=%d", rc);
    }
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            ESP_LOGI(TAG, "connected");
            /* Ask for encryption straight away; bonded hosts re-encrypt
             * with stored keys, new hosts get a pairing request. */
            ble_gap_security_initiate(s_conn);
        } else {
            advertise();
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnected (reason 0x%03X)", event->disconnect.reason);
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_encrypted = false;
        s_report_notify = false;
        s_batt_notify = false;
        advertise();
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;

    case BLE_GAP_EVENT_ENC_CHANGE:
        s_encrypted = event->enc_change.status == 0;
        ESP_LOGI(TAG, "encryption %s", s_encrypted ? "on" : "failed");
        if (s_encrypted) {
            request_fast_connection(event->enc_change.conn_handle);
        }
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_report_handle) {
            s_report_notify = event->subscribe.cur_notify;
            ESP_LOGI(TAG, "mouse reports %s", s_report_notify ? "on" : "off");
        } else if (event->subscribe.attr_handle == s_batt_handle) {
            s_batt_notify = event->subscribe.cur_notify;
        }
        break;

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        /* Host lost its keys (e.g. "forget device"): drop ours and re-pair. */
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    case BLE_GAP_EVENT_CONN_UPDATE: {
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->conn_update.conn_handle, &desc) == 0) {
            ESP_LOGI(TAG, "interval %.2f ms, latency %d",
                     desc.conn_itvl * 1.25f, desc.conn_latency);
        }
        break;
    }

    default:
        break;
    }
    return 0;
}

static void advertise(void)
{
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));

    static const ble_uuid16_t hid_uuid = BLE_UUID16_INIT(0x1812);
    const char *name = ble_svc_gap_device_name();

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.appearance = APPEARANCE_HID_MOUSE;
    fields.appearance_is_present = 1;
    fields.uuids16 = &hid_uuid;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    fields.name = (const uint8_t *)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv fields rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params adv;
    memset(&adv, 0, sizeof(adv));
    adv.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv.itvl_min = 48; /* 30 ms (x 0.625 ms) */
    adv.itvl_max = 80; /* 50 ms              */

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &adv, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "adv start rc=%d", rc);
    }
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    advertise();
    ESP_LOGI(TAG, "advertising as \"%s\"", ble_svc_gap_device_name());
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "host reset, reason %d", reason);
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* ------------------------------------------------------------------ */
/* Public API                                                         */
/* ------------------------------------------------------------------ */
esp_err_t ble_mouse_init(const char *name)
{
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init: %s", esp_err_to_name(err));
        return err;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    /* "Just works" pairing with bonding + LE Secure Connections */
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(s_services);
    if (rc == 0) {
        rc = ble_gatts_add_svcs(s_services);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "GATT setup rc=%d", rc);
        return ESP_FAIL;
    }

    ble_svc_gap_device_name_set(name);
    ble_svc_gap_device_appearance_set(APPEARANCE_HID_MOUSE);
    ble_store_config_init();

    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

bool ble_mouse_is_connected(void)
{
    return s_conn != BLE_HS_CONN_HANDLE_NONE;
}

bool ble_mouse_is_ready(void)
{
    return s_conn != BLE_HS_CONN_HANDLE_NONE && s_encrypted && s_report_notify;
}

int ble_mouse_send(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel)
{
    if (!ble_mouse_is_ready()) {
        return BLE_HS_ENOTCONN;
    }
    uint8_t report[4] = { buttons, (uint8_t)dx, (uint8_t)dy, (uint8_t)wheel };
    struct os_mbuf *om = ble_hs_mbuf_from_flat(report, sizeof(report));
    if (om == NULL) {
        return BLE_HS_ENOMEM;
    }
    int rc = ble_gatts_notify_custom(s_conn, s_report_handle, om); /* frees om */
    if (rc == 0) {
        memcpy(s_last_report, report, sizeof(report));
    }
    return rc;
}

void ble_mouse_set_battery(uint8_t percent)
{
    if (percent > 100) percent = 100;
    if (percent == s_battery) return;
    s_battery = percent;
    if (s_conn != BLE_HS_CONN_HANDLE_NONE && s_batt_notify) {
        ble_gatts_chr_updated(s_batt_handle);
    }
}

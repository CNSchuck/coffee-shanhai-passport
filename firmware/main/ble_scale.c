#include "ble_scale.h"
#include "dot_adv.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
void ble_store_config_init(void); /* provided by NimBLE store */
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include <string.h>

static const char *TAG = "ble_scale";

static SemaphoreHandle_t s_lock;
static ble_scale_snapshot_t s_snap;

// v4.3: the lock must exist before any UI/logic task can call the
// snapshot getters. In v4.2 it was created inside ble_scale_start(),
// which ran after the LVGL timers were created; a timer tick landing
// before that called xSemaphoreTake(NULL) and aborted -> reboot loop
// (screen black ~every 2.3 s, "Text" placeholder never updated).
// ble_scale_early_init() is called first thing in app_main, and the
// helpers below also tolerate a NULL lock as a belt-and-braces guard.
static void ble_lock(void)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
}
static void ble_unlock(void)
{
    if (s_lock) xSemaphoreGive(s_lock);
}

void ble_scale_early_init(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.scale.battery_percent = 0xFF;
    s_snap.scale.unit = 0xFF;
}
static tm_parser_t s_parser;

static uint8_t s_own_addr_type;
static bool s_synced;
static bool s_scanning;

// Diagnostic scan state (see ble_scale.h). Guarded by s_lock.
static bool s_diag_active;
static ble_diag_dev_t s_diag_devs[BLE_DIAG_MAX];
static uint8_t s_diag_addrs[BLE_DIAG_MAX][6];
static int s_diag_count;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_svc_start, s_svc_end;
static uint16_t s_notify_handle, s_write_handle, s_cccd_handle;
static int64_t s_next_scan_us;

// CERA58 control transport state (see ble_scale.h). The machine shares
// the FFF0/FFF1/FFF2 UUIDs with the DOT, so every handle below belongs
// to s_cera_conn only and is never mixed with the scale's s_conn handles.
// Owned by the NimBLE host task; ble_cera_write()/ble_cera_link_up()
// read the conn/handle words from the cera_control task (single-word
// reads, same pattern as ble_scale_send()).
static ble_cera_handler_t s_cera_handler;
static void *s_cera_handler_arg;
static bool s_cera_scanning;       // scan looking for PCM03S/CERA name
static bool s_cera_session_active; // establishing session: pause DOT scan
static bool s_cera_connecting;     // GAP connect pending
static uint16_t s_cera_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_cera_svc_start, s_cera_svc_end;
static uint16_t s_cera_notify_handle, s_cera_write_handle, s_cera_cccd_handle;
static bool s_cera_discovered;     // FFF1/FFF2/CCCD handles known
static bool s_cera_subscribed;     // CCCD written, notifications enabled
static uint8_t s_cera_peer_addr[6];
static uint8_t s_cera_peer_addr_type;
static char s_cera_peer_name[24];
// v5.7: FFF0-advertising fallback candidate (name unknown / not PCM03S).
// The real machine may broadcast without a recognisable name; after a
// few seconds with no name match we try the strongest FFF0 advertiser
// that is not the DOT.
static bool s_cera_fallback_valid;
static ble_addr_t s_cera_fallback_addr;
static char s_cera_fallback_name[24];
static int8_t s_cera_fallback_rssi;
static int64_t s_cera_scan_start_us;
static uint8_t s_dot_addr[6];
static uint8_t s_dot_addr_type;
static bool s_dot_addr_valid;
// v5.10: remembered DOT (from NVS via ble_scale_set_last_peer).
static uint8_t s_last_dot_addr[6];
static uint8_t s_last_dot_addr_type;
static bool s_last_dot_valid;
static int64_t s_scan_start_us;
static bool s_last_dot_wait_logged;
// v5.22: a DOT link is only READY after a valid Timemore frame
// (v5.26: CRC field 0x0000 accepted, real DOT leaves it unfilled)
// arrives. FFF0 alone matched unrelated devices (empty name, rssi -47
// in the 2026-12-28 log) and the UI showed "connected" with no data.
static bool s_dot_verified;
static int64_t s_dot_verify_deadline_us;
// v5.25: real DOT advertises broadcast type 01 (whitelist) and stayed
// silent after subscribe (notify=0 in v5.24 log): it likely only
// pushes data to a bonded/encrypted link. Track verified-mfg
// candidates (never blacklisted) and security-first discovery.
static bool s_dot_match_mfg;
static bool s_dot_security_pending;
static bool s_dot_discovery_started;
static int64_t s_dot_security_deadline_us;
static uint32_t s_dot_notify_count;
// Addresses that failed first-frame verification: skip for a while so
// the scan can move on to the real scale instead of re-trying them.
#define DOT_BLACKLIST_MAX 4
#define DOT_BLACKLIST_US 60000000LL
static struct { uint8_t addr[6]; int64_t until_us; } s_dot_blacklist[DOT_BLACKLIST_MAX];
static int s_dot_blacklist_next;

static void dot_blacklist_add(const uint8_t addr[6])
{
    memcpy(s_dot_blacklist[s_dot_blacklist_next].addr, addr, 6);
    s_dot_blacklist[s_dot_blacklist_next].until_us =
        esp_timer_get_time() + DOT_BLACKLIST_US;
    s_dot_blacklist_next = (s_dot_blacklist_next + 1) % DOT_BLACKLIST_MAX;
}
static bool dot_blacklisted(const uint8_t addr[6])
{
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < DOT_BLACKLIST_MAX; i++)
        if (s_dot_blacklist[i].until_us > now &&
            memcmp(s_dot_blacklist[i].addr, addr, 6) == 0)
            return true;
    return false;
}
static void set_status(ble_scale_status_t st, int err);
// Blacklist the current DOT candidate and forget it if it was the
// remembered scale (a false READY may have recorded a wrong address).
static void dot_blacklist_current(const char *why)
{
    if (!s_dot_addr_valid) return;
    ESP_LOGW(TAG, "DOT candidate blacklisted 60s (%s) ..%02X%02X",
             why, s_dot_addr[1], s_dot_addr[0]);
    dot_blacklist_add(s_dot_addr);
    if (s_last_dot_valid &&
        memcmp(s_last_dot_addr, s_dot_addr, 6) == 0) {
        s_last_dot_valid = false;
        ESP_LOGW(TAG, "remembered DOT forgotten (%s)", why);
    }
}
// Discovery failed (no FFF0 / FFF1 / FFF2 / CCCD): this is not a DOT.
// Blacklist + disconnect so the scan moves on instead of retrying
// the same wrong device forever (v5.22 Midea loop).
static void dot_discovery_failed(uint16_t conn, const char *why, int err)
{
    if (s_dot_match_mfg) {
        ESP_LOGW(TAG, "DOT (verified mfg) discovery failed (%s), "
                      "no blacklist, will retry", why);
    } else {
        dot_blacklist_current(why);
    }
    s_dot_verify_deadline_us = 0;
    set_status(BLE_SCALE_SCANNING, err);
    if (conn != BLE_HS_CONN_HANDLE_NONE)
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    s_next_scan_us = esp_timer_get_time() + 500000;
}
static void hex_str(char *out, size_t cap, const uint8_t *data, size_t len)
{
    size_t o = 0;
    if (!cap) return;
    for (size_t i = 0; i < len && o + 3 < cap; i++)
        o += (size_t)snprintf(out + o, cap - o, "%02x", data[i]);
    out[o < cap ? o : cap - 1] = '\0';
}

static void cera_emit(ble_cera_evt_t evt, int status,
                      const uint8_t *data, uint16_t len)
{
    // Handler contract: non-blocking (cera_control posts to a queue).
    if (s_cera_handler) s_cera_handler(evt, status, data, len,
                                       s_cera_handler_arg);
}

static int cera_gap_event(struct ble_gap_event *event, void *arg);
static bool cera_scan_found(const struct ble_gap_disc_desc *disc,
                            const char *name);

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void set_status(ble_scale_status_t st, int err)
{
    ble_lock();
    s_snap.status = st;
    if (err) s_snap.last_error = err;
    ble_unlock();
}

void ble_scale_snapshot(ble_scale_snapshot_t *out)
{
    ble_lock();
    *out = s_snap;
    ble_unlock();
}

bool ble_scale_ready(void)
{
    ble_lock();
    // v5.26: READY, or weight frames actually streaming on a
    // connected link (CRC=0x0000 frames once left READY lagging
    // behind working readings; status text must follow the data).
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    bool ready = s_write_handle != 0 &&
                 (s_snap.status == BLE_SCALE_READY ||
                  (s_snap.status == BLE_SCALE_CONNECTED &&
                   s_snap.scale.have_weight &&
                   s_snap.scale.frames_ok > 0 &&
                   now - s_snap.scale.last_frame_ms < 2000));
    ble_unlock();
    return ready;
}

void ble_scale_set_last_peer(const uint8_t addr[6], uint8_t addr_type)
{
    if (!addr) { s_last_dot_valid = false; return; }
    memcpy(s_last_dot_addr, addr, 6);
    s_last_dot_addr_type = addr_type;
    s_last_dot_valid = true;
    ESP_LOGI(TAG, "remembered DOT ..%02X%02X type=%u",
             addr[1], addr[0], addr_type);
}

bool ble_scale_peer_info(uint8_t addr_out[6], uint8_t *addr_type_out,
                         char *name_out, size_t name_cap)
{
    if (!s_dot_addr_valid) return false;
    if (addr_out) memcpy(addr_out, s_dot_addr, 6);
    if (addr_type_out) *addr_type_out = s_dot_addr_type;
    if (name_out && name_cap) {
        ble_scale_snapshot_t snap;
        ble_scale_snapshot(&snap);
        strncpy(name_out, snap.peer_name, name_cap - 1);
        name_out[name_cap - 1] = '\0';
    }
    return true;
}

bool ble_scale_send(const uint8_t *frame, size_t len)
{
    if (s_conn == BLE_HS_CONN_HANDLE_NONE || s_write_handle == 0) return false;
    // Same FFF2 UUID as the CERA machine: the handles are per-connection,
    // and this must only ever address the scale's connection.
    if (s_conn == s_cera_conn) {
        ESP_LOGE(TAG, "scale send refused: conn handle collides with CERA");
        return false;
    }
    int rc = ble_gattc_write_no_rsp_flat(s_conn, s_write_handle, frame, len);
    if (rc != 0) ESP_LOGW(TAG, "write failed rc=%d", rc);
    return rc == 0;
}

static void send_read(uint8_t cmd)
{
    uint8_t frame[16];
    size_t n = tm_cmd_read(cmd, frame, sizeof(frame));
    if (n) ble_scale_send(frame, n);
}

// ---------------------------------------------------------------- discovery

static int dsc_cb(uint16_t conn, const struct ble_gatt_error *error,
                  uint16_t chr_val_handle, const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)chr_val_handle;
    (void)arg;
    if (conn != s_conn) return 0; // stale callback from a dead link
    if (error->status == 0 && dsc &&
        ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) {
        s_cccd_handle = dsc->handle;
    }
    if (error->status == BLE_HS_EDONE) {
        if (s_cccd_handle) {
            const uint8_t enable[2] = {0x01, 0x00};
            int rc = ble_gattc_write_flat(conn, s_cccd_handle, enable, 2, NULL, NULL);
            ESP_LOGI(TAG, "subscribe CCCD handle=%u rc=%d", s_cccd_handle, rc);
            if (rc == 0) {
                // v5.22: subscribed != verified. Stay CONNECTED until
                // the first valid Timemore frame (weight pushes
                // every 100 ms, read replies also count); ble_scale_tick
                // disconnects after 10 s of silence (blacklist unless verified mfg).
                s_dot_verified = false;
                s_dot_notify_count = 0;
                s_dot_verify_deadline_us = esp_timer_get_time() + 10000000;
                set_status(BLE_SCALE_CONNECTED, 0);
                ESP_LOGI(TAG, "DOT subscribed, verifying first frame (10s)");
                send_read(TM_CMD_BATTERY);
                send_read(TM_CMD_UNIT);
                send_read(TM_CMD_TIMER);
            } else {
                dot_discovery_failed(conn, "subscribe failed", rc);
            }
        } else {
            ESP_LOGW(TAG, "no CCCD found");
            dot_discovery_failed(conn, "no CCCD", -1);
        }
    }
    return 0;
}

static int chr_cb(uint16_t conn, const struct ble_gatt_error *error,
                  const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (conn != s_conn) return 0; // stale callback from a dead link
    if (error->status == 0 && chr) {
        uint16_t uuid = ble_uuid_u16(&chr->uuid.u);
        if (uuid == TM_NOTIFY_UUID) s_notify_handle = chr->val_handle;
        if (uuid == TM_WRITE_UUID) s_write_handle = chr->val_handle;
        ESP_LOGI(TAG, "chr uuid=%04x val_handle=%u props=%02x", uuid,
                 chr->val_handle, chr->properties);
    }
    if (error->status == BLE_HS_EDONE) {
        if (s_notify_handle && s_write_handle) {
            int rc = ble_gattc_disc_all_dscs(conn, s_notify_handle, s_svc_end,
                                             dsc_cb, NULL);
            if (rc != 0) dot_discovery_failed(conn, "descriptor discovery failed", rc);
        } else {
            ESP_LOGW(TAG, "FFF1/FFF2 not found (notify=%u write=%u)",
                     s_notify_handle, s_write_handle);
            dot_discovery_failed(conn, "FFF1/FFF2 not found", -2);
        }
    }
    return 0;
}

static int svc_cb(uint16_t conn, const struct ble_gatt_error *error,
                  const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (conn != s_conn) return 0; // stale callback from a dead link
    if (error->status == 0 && svc) {
        s_svc_start = svc->start_handle;
        s_svc_end = svc->end_handle;
        ESP_LOGI(TAG, "svc FFF0 handles %u..%u", s_svc_start, s_svc_end);
    }
    if (error->status == BLE_HS_EDONE) {
        if (s_svc_start) {
            int rc = ble_gattc_disc_all_chrs(conn, s_svc_start, s_svc_end,
                                             chr_cb, NULL);
            if (rc != 0) dot_discovery_failed(conn, "characteristic discovery failed", rc);
        } else {
            ESP_LOGW(TAG, "service FFF0 not found");
            dot_discovery_failed(conn, "no FFF0 service", -3);
        }
    }
    return 0;
}

// ---------------------------------------------------------------- GAP

// Match flags. FFF0 is a generic service (the CERA machine and
// plenty of unrelated devices advertise it), so it is recorded for
// diagnostics but NEVER auto-connects on its own. Auto-connect needs
// a DOT name (scan response) or verified manufacturer data:
// Timemore company id + broadcast type (01/02) + device type 01.
// v5.22 matched the type bytes alone and looped on a Midea device
// (mfg=a8060101..., no FFF0); the official protocol does not publish
// the company id, so DOT_MATCH_MFG stays off until a real DOT
// advertisement is captured (see dot_adv.h). Type-byte-only hits are
// DOT_MATCH_MFG_TYPE: diagnostic log only, never auto-connect.
#define DOT_MATCH_NAME     0x01
#define DOT_MATCH_MFG      0x02
#define DOT_MATCH_SVC      0x04
#define DOT_MATCH_MFG_TYPE 0x08
static int adv_dot_match(const struct ble_gap_disc_desc *disc,
                         char *name_out, size_t cap,
                         char *mfg_hex, size_t mfg_cap)
{
    if (name_out && cap) name_out[0] = '\0';
    if (mfg_hex && mfg_cap) mfg_hex[0] = '\0';
    struct ble_hs_adv_fields fields;
    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) != 0) {
        return 0;
    }
    int match = 0;
    for (int i = 0; i < fields.num_uuids16; i++) {
        if (ble_uuid_u16(&fields.uuids16[i].u) == TM_SERVICE_UUID)
            match |= DOT_MATCH_SVC;
    }
    if (fields.name && fields.name_len) {
        char name[32] = {0};
        size_t n = fields.name_len < sizeof(name) - 1
                       ? fields.name_len : sizeof(name) - 1;
        memcpy(name, fields.name, n);
        if (name_out && cap) {
            size_t cn = n < cap - 1 ? n : cap - 1;
            memcpy(name_out, name, cn);
            name_out[cn] = '\0';
        }
        char lower[32];
        for (size_t i = 0; i < n; i++) {
            char c = name[i];
            lower[i] = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
        }
        lower[n] = '\0';
        if (strstr(lower, "timemore") || strstr(lower, "dot") ||
            strstr(lower, "black mirror") || strstr(lower, "blackmirror") ||
            strstr(lower, "tes017"))
            match |= DOT_MATCH_NAME;
    }
    if (fields.mfg_data && fields.mfg_data_len) {
        if (mfg_hex && mfg_cap)
            hex_str(mfg_hex, mfg_cap, fields.mfg_data,
                    fields.mfg_data_len < 16 ? fields.mfg_data_len : 16);
        const uint8_t *m = fields.mfg_data;
        if (dot_adv_mfg_verified(m, fields.mfg_data_len,
                                 TIMEMORE_COMPANY_ID))
            match |= DOT_MATCH_MFG;
        else if (dot_adv_mfg_type_bytes(m, fields.mfg_data_len))
            match |= DOT_MATCH_MFG_TYPE;
    }
    return match;
}
static bool name_is_cera(const char *name)
{
    char lower[24];
    size_t n = strlen(name);
    if (n >= sizeof(lower)) n = sizeof(lower) - 1;
    for (size_t i = 0; i < n; i++) {
        char c = name[i];
        lower[i] = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
    }
    lower[n] = '\0';
    // CeraLib: machine advertises as "Hi-t-<id>_<addr4>", no FFF0 in adv
    return strstr(lower, "pcm03") || strstr(lower, "cera") || strstr(lower, "hi-t-");
}

// Record one advertiser for the diagnostic list (dedup by address).
static void diag_record(const struct ble_gap_disc_desc *disc)
{
    struct ble_hs_adv_fields fields;
    bool parsed = ble_hs_adv_parse_fields(&fields, disc->data,
                                          disc->length_data) == 0;
    ble_lock();
    int idx = -1;
    for (int i = 0; i < s_diag_count; i++) {
        if (memcmp(s_diag_addrs[i], disc->addr.val, 6) == 0) { idx = i; break; }
    }
    if (idx < 0) {
        if (s_diag_count >= BLE_DIAG_MAX) {
            // Evict the weakest non-candidate so a late-appearing
            // coffee machine is never locked out by random devices.
            int evict = -1;
            for (int i = 0; i < s_diag_count; i++) {
                if (!s_diag_devs[i].is_cera &&
                    (evict < 0 || s_diag_devs[i].rssi < s_diag_devs[evict].rssi))
                    evict = i;
            }
            if (evict < 0) { ble_unlock(); return; }
            idx = evict;
            memset(&s_diag_devs[idx], 0, sizeof(s_diag_devs[idx]));
            memcpy(s_diag_addrs[idx], disc->addr.val, 6);
        } else {
        idx = s_diag_count++;
        memset(&s_diag_devs[idx], 0, sizeof(s_diag_devs[idx]));
        memcpy(s_diag_addrs[idx], disc->addr.val, 6);
        }
        char nm[24] = {0};
        char uuids[24] = {0};
        char mfg[40] = {0};
        if (parsed) {
            if (fields.name && fields.name_len) {
                size_t nn = fields.name_len < sizeof(nm)-1 ? fields.name_len : sizeof(nm)-1;
                memcpy(nm, fields.name, nn);
            }
            size_t uo = 0;
            for (int i = 0; i < fields.num_uuids16 && uo + 6 < sizeof(uuids); i++)
                uo += (size_t)snprintf(uuids + uo, sizeof(uuids) - uo,
                                       "%s%04x", i ? "," : "",
                                       ble_uuid_u16(&fields.uuids16[i].u));
            if (fields.mfg_data && fields.mfg_data_len)
                hex_str(mfg, sizeof(mfg), fields.mfg_data,
                        fields.mfg_data_len < 16 ? fields.mfg_data_len : 16);
        }
        ESP_LOGI(TAG, "scan seen %02X:%02X rssi=%d type=%u name='%s' "
                      "uuids=[%s] mfg=%s",
                 disc->addr.val[1], disc->addr.val[0], disc->rssi,
                 disc->addr.type, nm, uuids, mfg[0] ? mfg : "-");
    }
    ble_diag_dev_t *d = &s_diag_devs[idx];
    d->rssi = disc->rssi;
    memcpy(d->addr, disc->addr.val, 6);
    d->addr_type = disc->addr.type;
    if (parsed) {
        if (fields.name && fields.name_len) {
            size_t n = fields.name_len < sizeof(d->name) - 1
                           ? fields.name_len : sizeof(d->name) - 1;
            memcpy(d->name, fields.name, n);
            d->name[n] = '\0';
        }
        if (fields.num_uuids16 > 0) {
            d->uuid_count = 0;
            for (int i = 0; i < fields.num_uuids16 && d->uuid_count < 4; i++)
                d->uuids16[d->uuid_count++] = ble_uuid_u16(&fields.uuids16[i].u);
        }
        if (fields.mfg_data && fields.mfg_data_len) d->has_mfg_data = true;
    }
    // Candidate = recognisable name OR advertises FFF0 (and is not
    // named like the DOT scale, which shares the FFF0 service).
    bool fff0 = false;
    for (int i = 0; i < d->uuid_count; i++)
        if (d->uuids16[i] == 0xFFF0) fff0 = true;
    char lower[24]; size_t ln = strlen(d->name);
    if (ln >= sizeof(lower)) ln = sizeof(lower) - 1;
    for (size_t i = 0; i < ln; i++) {
        char c = d->name[i];
        lower[i] = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
    }
    lower[ln] = '\0';
    bool dot_named = strstr(lower, "timemore") || strstr(lower, "dot") ||
                     strstr(lower, "tes017");
    int dot_m = adv_dot_match(disc, NULL, 0, NULL, 0);
    bool dot_like = dot_named ||
                    (dot_m & (DOT_MATCH_MFG | DOT_MATCH_MFG_TYPE));
    d->is_cera = name_is_cera(d->name) || (fff0 && !dot_like);
    ble_unlock();
}

static void dot_start_discovery(void)
{
    if (s_dot_discovery_started ||
        s_conn == BLE_HS_CONN_HANDLE_NONE) return;
    s_dot_discovery_started = true;
    s_dot_security_pending = false;
    ble_gattc_exchange_mtu(s_conn, NULL, NULL);
    ble_uuid16_t uuid = BLE_UUID16_INIT(TM_SERVICE_UUID);
    int rc = ble_gattc_disc_svc_by_uuid(s_conn, &uuid.u, svc_cb, NULL);
    ESP_LOGI(TAG, "DOT discovery started rc=%d", rc);
    if (rc != 0) set_status(BLE_SCALE_ERROR, rc);
}
static void dot_log_security(const char *when, int status)
{
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(s_conn, &desc) == 0) {
        ESP_LOGI(TAG, "DOT security %s status=%d encrypted=%u "
                      "authenticated=%u bonded=%u key_size=%u",
                 when, status, desc.sec_state.encrypted,
                 desc.sec_state.authenticated, desc.sec_state.bonded,
                 desc.sec_state.key_size);
    } else {
        ESP_LOGW(TAG, "DOT security %s status=%d (no conn desc)",
                 when, status);
    }
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        if (s_diag_active) { // scan-only, never connect during diagnostics
            diag_record(&event->disc);
            return 0;
        }
        if (s_cera_scanning) { // CERA search owns the scan; DOT paused
            diag_record(&event->disc); // keep the scan page populated
            struct ble_hs_adv_fields fields;
            char name[24] = {0};
            bool fff0 = false;
            if (ble_hs_adv_parse_fields(&fields, event->disc.data,
                                        event->disc.length_data) == 0) {
                if (fields.name && fields.name_len) {
                    size_t n = fields.name_len < sizeof(name) - 1
                                   ? fields.name_len : sizeof(name) - 1;
                    memcpy(name, fields.name, n);
                }
                for (int i = 0; i < fields.num_uuids16; i++)
                    if (ble_uuid_u16(&fields.uuids16[i].u) == 0xFFF0)
                        fff0 = true;
            }
            if (name_is_cera(name)) {
                cera_scan_found(&event->disc, name);
            } else if (fff0 &&
                       !(s_dot_addr_valid &&
                         memcmp(s_dot_addr, event->disc.addr.val, 6) == 0)) {
                // Unknown-name FFF0 advertiser: remember the strongest
                // as fallback (tried after 5 s, see ble_scale_tick).
                char lower[24]; size_t ln = strlen(name);
                if (ln >= sizeof(lower)) ln = sizeof(lower) - 1;
                for (size_t i = 0; i < ln; i++) {
                    char c = name[i];
                    lower[i] = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
                }
                lower[ln] = '\0';
                bool dot_named = strstr(lower, "timemore") ||
                                 strstr(lower, "dot") ||
                                 strstr(lower, "tes017") ||
                                 (adv_dot_match(&event->disc, NULL, 0,
                                                NULL, 0) &
                                  (DOT_MATCH_MFG | DOT_MATCH_MFG_TYPE));
                if (!dot_named &&
                    (!s_cera_fallback_valid ||
                     event->disc.rssi > s_cera_fallback_rssi)) {
                    s_cera_fallback_valid = true;
                    s_cera_fallback_addr = event->disc.addr;
                    s_cera_fallback_rssi = event->disc.rssi;
                    strncpy(s_cera_fallback_name, name,
                            sizeof(s_cera_fallback_name) - 1);
                    ESP_LOGI(TAG, "CERA fallback candidate '%s' rssi=%d",
                             name, event->disc.rssi);
                }
            }
            return 0;
        }
        if (s_cera_session_active) return 0; // DOT auto-connect paused
        char name[24] = {0};
        char mfg[40] = {0};
        int dot_m = adv_dot_match(&event->disc, name, sizeof(name),
                                  mfg, sizeof(mfg));
        if (!(dot_m & (DOT_MATCH_NAME | DOT_MATCH_MFG))) {
            // Pure-FFF0 and unverified-mfg advertisers never
            // auto-connect. Log (throttled) so a real DOT with an
            // unexpected name/mfg layout is visible in the serial
            // log, company id included, for identification.
            if (dot_m & (DOT_MATCH_SVC | DOT_MATCH_MFG_TYPE)) {
                // Per-address throttle: a single last-address slot
                // spams when two advertisers alternate (v5.23 log:
                // midea x2 + DOT, hundreds of lines).
                static struct { uint8_t addr[6]; int64_t us; } ignored[8];
                static unsigned ignored_next;
                int64_t now_us = esp_timer_get_time();
                int slot = -1;
                for (int i = 0; i < 8; i++)
                    if (memcmp(ignored[i].addr, event->disc.addr.val, 6) == 0)
                        slot = i;
                if (slot < 0 || now_us - ignored[slot].us > 30000000) {
                    if (slot < 0) {
                        slot = (int)ignored_next;
                        ignored_next = (ignored_next + 1) % 8;
                        memcpy(ignored[slot].addr, event->disc.addr.val, 6);
                    }
                    ignored[slot].us = now_us;
                    ESP_LOGI(TAG, "advertiser ignored (no verified DOT "
                                  "name/mfg%s%s) ..%02X%02X name='%s' "
                                  "rssi=%d mfg=%s",
                             (dot_m & DOT_MATCH_SVC) ? " fff0" : "",
                             (dot_m & DOT_MATCH_MFG_TYPE) ? " mfg-type" : "",
                             event->disc.addr.val[1],
                             event->disc.addr.val[0], name,
                             event->disc.rssi, mfg[0] ? mfg : "-");
                }
            }
            return 0;
        }
        if (dot_blacklisted(event->disc.addr.val)) return 0;
        // v5.10: prefer the remembered DOT. A different DOT-named
        // advertiser is ignored for the first 8 s of the scan; after
        // that any DOT wins (replaced scale / rotated address).
        if (s_last_dot_valid &&
            memcmp(s_last_dot_addr, event->disc.addr.val, 6) != 0 &&
            esp_timer_get_time() - s_scan_start_us < 8000000) {
            if (!s_last_dot_wait_logged) {
                s_last_dot_wait_logged = true;
                ESP_LOGI(TAG, "DOT candidate '%s' ignored briefly: "
                              "waiting for remembered scale", name);
            }
            return 0;
        }
        ESP_LOGI(TAG, "found DOT candidate name='%s' rssi=%d match=%s%s%s "
                      "mfg=%s ..%02X%02X", name, event->disc.rssi,
                 (dot_m & DOT_MATCH_NAME) ? "name" : "",
                 (dot_m & DOT_MATCH_NAME) && (dot_m & DOT_MATCH_MFG) ? "+" : "",
                 (dot_m & DOT_MATCH_MFG) ? "mfg" : "",
                 mfg[0] ? mfg : "-", event->disc.addr.val[1],
                 event->disc.addr.val[0]);
        ble_lock();
        strncpy(s_snap.peer_name, name, sizeof(s_snap.peer_name) - 1);
        s_snap.rssi = event->disc.rssi;
        ble_unlock();
        memcpy(s_dot_addr, event->disc.addr.val, 6);
        s_dot_addr_type = event->disc.addr.type;
        s_dot_addr_valid = true;
        s_dot_match_mfg = (dot_m & DOT_MATCH_MFG) != 0;
        ble_gap_disc_cancel();
        s_scanning = false;
        set_status(BLE_SCALE_CONNECTING, 0);
        int rc = ble_gap_connect(s_own_addr_type, &event->disc.addr, 10000,
                                 NULL, gap_event, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "connect start failed rc=%d", rc);
            set_status(BLE_SCALE_ERROR, rc);
            s_next_scan_us = esp_timer_get_time() + 1000000;
        }
        return 0;
    }
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            s_dot_verified = false;
            s_dot_verify_deadline_us = 0;
            s_svc_start = s_svc_end = 0;
            s_notify_handle = s_write_handle = s_cccd_handle = 0;
            tm_parser_init(&s_parser);
            set_status(BLE_SCALE_CONNECTED, 0);
            ESP_LOGI(TAG, "connected handle=%u mfg_verified=%d",
                     s_conn, (int)s_dot_match_mfg);
            s_dot_discovery_started = false;
            // Whitelist (broadcast type 01) scale: pair/bond first,
            // then discover+subscribe on the encrypted link. If the
            // scale refuses security, fall back to plain discovery.
            dot_log_security("before initiate", 0);
            int rc = ble_gap_security_initiate(s_conn);
            ESP_LOGI(TAG, "DOT security initiate rc=%d", rc);
            if (rc == 0) {
                s_dot_security_pending = true;
                s_dot_security_deadline_us =
                    esp_timer_get_time() + 6000000;
            } else {
                dot_start_discovery();
            }
        } else {
            ESP_LOGW(TAG, "connect failed status=%d", event->connect.status);
            s_conn = BLE_HS_CONN_HANDLE_NONE;
            set_status(BLE_SCALE_ERROR, event->connect.status);
            s_next_scan_us = esp_timer_get_time() + 1000000;
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnected reason=%d", event->disconnect.reason);
        s_dot_verified = false;
        s_dot_verify_deadline_us = 0;
        s_dot_security_pending = false;
        s_dot_discovery_started = false;
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_notify_handle = s_write_handle = s_cccd_handle = 0;
        ble_lock();
        s_snap.status = BLE_SCALE_SCANNING;
        s_snap.scale.have_weight = false;
        ble_unlock();
        s_next_scan_us = esp_timer_get_time() + 500000;
        return 0;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        // Only the scale link's FFF1 may reach the DOT parser (the
        // CERA link shares the FFF0/FFF1/FFF2 UUIDs).
        if (event->notify_rx.conn_handle != s_conn ||
            (s_notify_handle &&
             event->notify_rx.attr_handle != s_notify_handle))
            return 0;
        uint8_t buf[64];
        uint16_t len = 0;
        if (ble_hs_mbuf_to_flat(event->notify_rx.om, buf, sizeof(buf), &len) == 0) {
            s_dot_notify_count++;
            // Raw frames: all until verified, then first 10 + every
            // 100th, so weight scaling / CRC variant stay observable
            // without flooding the log at 10 frames/s.
            if (!s_dot_verified || s_dot_notify_count <= 10 ||
                s_dot_notify_count % 100 == 0) {
                char hex[130];
                hex_str(hex, sizeof(hex), buf, len);
                ESP_LOGI(TAG, "DOT notify #%lu len=%u hex=%s",
                         (unsigned long)s_dot_notify_count, len, hex);
            }
            ble_lock();
            uint32_t crc_ok_before = s_snap.scale.frames_crc_ok;
            uint32_t crc_bad_before = s_snap.scale.frames_crc_bad;
            tm_parser_feed(&s_parser, buf, len, &s_snap.scale, now_ms());
            bool crc_ok = s_snap.scale.frames_crc_ok > crc_ok_before;
            bool crc_bad = s_snap.scale.frames_crc_bad > crc_bad_before;
            int32_t weight_raw = s_snap.scale.weight_raw;
            int16_t flow_raw = s_snap.scale.flow_raw;
            uint16_t timer_s = s_snap.scale.timer_s;
            ble_unlock();
            // v5.26: weight scaling check -- raw value every 100th
            // notify (~10 s) so a known weight settles mg vs 0.1 g.
            if (s_dot_notify_count % 100 == 0)
                ESP_LOGI(TAG, "DOT weight_raw=%ld flow_raw=%d timer_s=%u",
                         (long)weight_raw, (int)flow_raw,
                         (unsigned)timer_s);
            if (!s_dot_verified && crc_ok) {
                s_dot_verified = true;
                s_dot_verify_deadline_us = 0;
                set_status(BLE_SCALE_READY, 0);
                ESP_LOGI(TAG, "DOT verified: first valid frame, "
                              "weight_raw=%ld", (long)weight_raw);
            } else if (!s_dot_verified && crc_bad) {
                ESP_LOGW(TAG, "DOT frame seen but CRC mismatch, "
                              "not verified yet");
            }
        }
        return 0;
    }
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.conn_handle == s_conn) {
            dot_log_security("encryption_change",
                             event->enc_change.status);
            // Encrypted or refused: either way proceed to discovery
            // so a non-bonding scale still gets a chance.
            dot_start_discovery();
        }
        return 0;
    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        ESP_LOGW(TAG, "DOT repeat pairing: deleting old bond, retry");
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle,
                              &desc) == 0)
            ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        ESP_LOGI(TAG, "DOT passkey action=%u numcmp=%lu",
                 event->passkey.params.action,
                 (unsigned long)event->passkey.params.numcmp);
        if (event->passkey.params.action ==
            BLE_SM_IOACT_NUMCMP) {
            struct ble_sm_io pkey = {0};
            pkey.action = event->passkey.params.action;
            pkey.numcmp_accept = 1;
            ble_sm_inject_io(event->passkey.conn_handle, &pkey);
        }
        return 0;
    case BLE_GAP_EVENT_DISC_COMPLETE:
        s_scanning = false;
        if (!s_diag_active)
            s_next_scan_us = esp_timer_get_time() + 500000;
        return 0;
    default:
        return 0;
    }
}

static void start_scan(void)
{
    if (s_diag_active || s_cera_scanning || s_cera_session_active) return;
    struct ble_gap_disc_params params = {0};
    params.passive = 0;            // active scan: get scan-response name
    params.filter_duplicates = 0; // v5.7: scan reusable for diag/CERA
    params.itvl = 0x0060;          // 60 ms
    params.window = 0x0060;        // v5.8 100% duty: window==itvl
    int rc = ble_gap_disc(s_own_addr_type, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc == 0) {
        s_scanning = true;
        s_scan_start_us = esp_timer_get_time();
        s_last_dot_wait_logged = false;
        set_status(BLE_SCALE_SCANNING, 0);
        ESP_LOGI(TAG, "scanning for DOT...");
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "scan start failed rc=%d", rc);
        set_status(BLE_SCALE_ERROR, rc);
        s_next_scan_us = esp_timer_get_time() + 2000000;
    }
}

void ble_scale_tick(void)
{
    // First-frame verification timeout: subscribed but no valid
    // Timemore frame in 10 s. Verified-mfg DOT: disconnect + retry,
    // never blacklist. Others: blacklist 60 s, keep scanning.
    if (s_conn != BLE_HS_CONN_HANDLE_NONE && s_dot_security_pending &&
        s_dot_security_deadline_us &&
        esp_timer_get_time() > s_dot_security_deadline_us) {
        ESP_LOGW(TAG, "DOT security pending >6s, proceeding to "
                      "discovery anyway");
        dot_log_security("security timeout", 0);
        dot_start_discovery();
    }
    if (s_conn != BLE_HS_CONN_HANDLE_NONE && !s_dot_verified &&
        s_dot_verify_deadline_us &&
        esp_timer_get_time() > s_dot_verify_deadline_us) {
        ESP_LOGW(TAG, "DOT verify timeout: no valid frame in 10s "
                      "(notify=%lu mfg_verified=%d), disconnect%s "
                      "..%02X%02X",
                 (unsigned long)s_dot_notify_count,
                 (int)s_dot_match_mfg,
                 s_dot_match_mfg ? " + retry (no blacklist)"
                                 : " + blacklist 60s",
                 s_dot_addr[1], s_dot_addr[0]);
        dot_log_security("verify timeout", 0);
        s_dot_verify_deadline_us = 0;
        if (!s_dot_match_mfg)
            dot_blacklist_current("failed verification");
        uint16_t conn = s_conn;
        set_status(BLE_SCALE_SCANNING, -4);
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
        s_next_scan_us = esp_timer_get_time() + 500000;
        return;
    }
    // v5.7 fallback: no name match within 5 s but an FFF0 advertiser
    // was seen -> try it (handshake verifies it really is the machine).
    if (s_cera_scanning && s_cera_fallback_valid &&
        esp_timer_get_time() - s_cera_scan_start_us > 5000000) {
        ESP_LOGW(TAG, "CERA no name match in 5s, trying FFF0 fallback "
                      "'%s' rssi=%d", s_cera_fallback_name,
                 s_cera_fallback_rssi);
        struct ble_gap_disc_desc disc = {0};
        disc.addr = s_cera_fallback_addr;
        disc.rssi = s_cera_fallback_rssi;
        char name[24];
        strncpy(name, s_cera_fallback_name, sizeof(name) - 1);
        name[sizeof(name) - 1] = '\0';
        s_cera_fallback_valid = false;
        cera_scan_found(&disc, name[0] ? name : "FFF0 device");
        return;
    }
    if (!s_synced || s_scanning || s_diag_active) return;
    if (s_cera_scanning || s_cera_session_active) return;
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) return;
    ble_scale_snapshot_t snap;
    ble_scale_snapshot(&snap);
    if (snap.status == BLE_SCALE_CONNECTING) return;
    if (esp_timer_get_time() < s_next_scan_us) return;
    start_scan();
}

// ---------------------------------------------------------- diagnostic scan

bool ble_diag_active(void) { return s_diag_active; }

void ble_diag_start(void)
{
    if (!s_synced || s_diag_active) return;
    if (ble_cera_active() || s_cera_session_active) {
        ESP_LOGW(TAG, "diagnostic scan refused: CERA control active");
        return;
    }
    ble_lock();
    s_diag_count = 0;
    memset(s_diag_devs, 0, sizeof(s_diag_devs));
    ble_unlock();
    s_diag_active = true;
    if (s_scanning) {
        // v5.7: reuse the running active scan (duplicates off). The old
        // cancel+restart raced: ble_gap_disc right after cancel returns
        // EALREADY and the scan page stayed empty forever.
        ESP_LOGI(TAG, "diagnostic scan reusing running scan");
        return;
    }
    struct ble_gap_disc_params params = {0};
    params.passive = 0;           // active: get scan-response names
    params.filter_duplicates = 0; // we dedup by address ourselves
    params.itvl = 0x0060;
    params.window = 0x0060; // v5.8 100% duty
    int rc = ble_gap_disc(s_own_addr_type, BLE_HS_FOREVER, &params,
                          gap_event, NULL);
    if (rc == 0) {
        s_scanning = true;
        ESP_LOGI(TAG, "diagnostic scan started (connected=%d)",
                 s_conn != BLE_HS_CONN_HANDLE_NONE);
    } else {
        ESP_LOGW(TAG, "diagnostic scan failed rc=%d", rc);
        s_diag_active = false;
        s_next_scan_us = esp_timer_get_time() + 500000;
    }
}

void ble_diag_stop(void)
{
    if (!s_diag_active) return;
    s_diag_active = false;
    if (s_scanning) {
        ble_gap_disc_cancel();
        s_scanning = false;
    }
    // ble_scale_tick() resumes the DOT search if we are not connected.
    s_next_scan_us = esp_timer_get_time() + 300000;
    ESP_LOGI(TAG, "diagnostic scan stopped, %d devices", s_diag_count);
}

static bool diag_is_cera(const ble_diag_dev_t *d)
{
    return d->is_cera;
}

int ble_diag_list(ble_diag_dev_t *out, int max)
{
    ble_lock();
    int total = s_diag_count;
    int n = 0;
    for (int pass = 0; pass < 2 && n < max; pass++) {
        for (int i = 0; i < total && n < max; i++) {
            if ((pass == 0) == diag_is_cera(&s_diag_devs[i]))
                out[n++] = s_diag_devs[i];
        }
    }
    ble_unlock();
    return n;
}

// ------------------------------------------------- CERA58 read-only probe
// Second BLE link alongside the DOT. READ-ONLY: the only GATT write ever
// sent is the CCCD subscription value (0x0001/0x0002). Everything learned
// goes to s_probe (screen + NVS) and to the serial log with PROBE prefix.
static probe_result_t s_probe;
static probe_status_t s_probe_status = PROBE_IDLE;
static uint16_t s_probe_conn = BLE_HS_CONN_HANDLE_NONE;
static uint32_t s_probe_rev;
static uint32_t s_probe_t0_ms; // connect time, for notification stamps
static int s_probe_svc_idx;    // service whose chrs are being discovered
static int s_probe_chr_idx;    // chr for dsc/read/subscribe phases

static void probe_set_status(probe_status_t st)
{
    ble_lock();
    s_probe_status = st;
    s_probe_rev++;
    ble_unlock();
}

probe_status_t ble_probe_status(void)
{
    ble_lock();
    probe_status_t st = s_probe_status;
    ble_unlock();
    return st;
}

uint32_t ble_probe_revision(void)
{
    ble_lock();
    uint32_t rev = s_probe_rev;
    ble_unlock();
    return rev;
}

bool ble_probe_snapshot(probe_result_t *out)
{
    ble_lock();
    bool have = s_probe.dev_name[0] != '\0' || s_probe.svc_count > 0;
    if (have) *out = s_probe;
    ble_unlock();
    return have;
}

void ble_probe_restore(const probe_result_t *saved)
{
    ble_lock();
    if (s_probe_status == PROBE_IDLE && s_probe.svc_count == 0 && saved) {
        s_probe = *saved;
        s_probe_rev++;
    }
    ble_unlock();
}

static void uuid_to_str(const ble_uuid_t *u, char *out, size_t cap)
{
    if (u->type == BLE_UUID_TYPE_16) {
        snprintf(out, cap, "%04X", ble_uuid_u16(u));
    } else if (u->type == BLE_UUID_TYPE_32) {
        snprintf(out, cap, "%08lX",
                 (unsigned long)((const ble_uuid32_t *)u)->value);
    } else if (u->type == BLE_UUID_TYPE_128) {
        const uint8_t *v = ((const ble_uuid128_t *)u)->value; // LE order
        snprintf(out, cap,
                 "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-"
                 "%02X%02X%02X%02X%02X%02X",
                 v[15], v[14], v[13], v[12], v[11], v[10], v[9], v[8],
                 v[7], v[6], v[5], v[4], v[3], v[2], v[1], v[0]);
    } else {
        snprintf(out, cap, "?");
    }
}

static void probe_log_table(void)
{
    static char lines[PROBE_MAX_LINES][PROBE_LINE_LEN];
    probe_result_t snap;
    if (!ble_probe_snapshot(&snap)) return;
    int n = probe_format_table(&snap, lines, PROBE_MAX_LINES);
    ESP_LOGI(TAG, "PROBE ===== GATT table (%d lines) =====", n);
    for (int i = 0; i < n; i++) ESP_LOGI(TAG, "PROBE %s", lines[i]);
    ESP_LOGI(TAG, "PROBE ===== end table =====");
}

static void probe_finish_discovery(void);
static void probe_next_svc_chrs(void);
static void probe_next_dsc(void);
static void probe_next_read(void);
static void probe_next_subscribe(void);

static int probe_sub_cb(uint16_t conn, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg)
{
    (void)conn; (void)attr;
    int idx = (int)(intptr_t)arg;
    ble_lock();
    if (idx >= 0 && idx < s_probe.chr_count && error->status == 0)
        s_probe.chr[idx].subscribed = true;
    s_probe_rev++;
    ble_unlock();
    ESP_LOGI(TAG, "PROBE subscribe chr[%d] status=%d", idx, error->status);
    s_probe_chr_idx = idx + 1;
    probe_next_subscribe();
    return 0;
}

static void probe_next_subscribe(void)
{
    while (s_probe_chr_idx < s_probe.chr_count) {
        int idx = s_probe_chr_idx;
        probe_chr_t c;
        ble_lock();
        c = s_probe.chr[idx];
        ble_unlock();
        bool want = (c.properties & 0x30) != 0 && c.cccd_handle != 0;
        if (!want) { s_probe_chr_idx++; continue; }
        uint16_t val = 0;
        if (c.properties & 0x10) val |= 0x0001; // notify
        if (c.properties & 0x20) val |= 0x0002; // indicate
        uint8_t bytes[2] = { (uint8_t)(val & 0xFF), (uint8_t)(val >> 8) };
        // The ONLY write the probe ever makes: CCCD subscription.
        int rc = ble_gattc_write_flat(s_probe_conn, c.cccd_handle, bytes, 2,
                                      probe_sub_cb, (void *)(intptr_t)idx);
        ESP_LOGI(TAG, "PROBE subscribe %s cccd h%u val=%u rc=%d",
                 c.uuid, c.cccd_handle, val, rc);
        if (rc == 0) return; // callback advances
        s_probe_chr_idx++;
    }
    probe_finish_discovery();
}

static int probe_read_cb(uint16_t conn, const struct ble_gatt_error *error,
                         struct ble_gatt_attr *attr, void *arg)
{
    (void)conn;
    int idx = (int)(intptr_t)arg;
    uint8_t buf[64];
    uint16_t len = 0;
    bool ok = error->status == 0 && attr &&
              ble_hs_mbuf_to_flat(attr->om, buf, sizeof(buf), &len) == 0;
    ble_lock();
    if (idx >= 0 && idx < s_probe.chr_count) {
        probe_chr_t *c = &s_probe.chr[idx];
        c->read_status = ok ? 1 : -1;
        c->read_len = ok && len > PROBE_READ_DATA ? PROBE_READ_DATA
                                                  : (uint8_t)len;
        if (ok && c->read_len) memcpy(c->read_val, buf, c->read_len);
    }
    s_probe_rev++;
    ble_unlock();
    char hex[64], asc[40];
    probe_hex(hex, sizeof(hex), buf, ok ? len : 0);
    probe_ascii(asc, sizeof(asc), buf, ok ? len : 0);
    ESP_LOGI(TAG, "PROBE read chr[%d] status=%d len=%u hex=%s ascii=\"%s\"",
             idx, error->status, ok ? len : 0, hex, asc);
    s_probe_chr_idx = idx + 1;
    probe_next_read();
    return 0;
}

static void probe_next_read(void)
{
    while (s_probe_chr_idx < s_probe.chr_count) {
        int idx = s_probe_chr_idx;
        probe_chr_t c;
        ble_lock();
        c = s_probe.chr[idx];
        ble_unlock();
        if (!(c.properties & 0x02)) { s_probe_chr_idx++; continue; }
        int rc = ble_gattc_read(s_probe_conn, c.val_handle, probe_read_cb,
                                (void *)(intptr_t)idx);
        ESP_LOGI(TAG, "PROBE read %s h%u rc=%d", c.uuid, c.val_handle, rc);
        if (rc == 0) return;
        ble_lock();
        if (idx < s_probe.chr_count) s_probe.chr[idx].read_status = -1;
        ble_unlock();
        s_probe_chr_idx++;
    }
    s_probe_chr_idx = 0;
    probe_next_subscribe();
}

static int probe_dsc_cb(uint16_t conn, const struct ble_gatt_error *error,
                        uint16_t chr_val_handle,
                        const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)conn; (void)arg;
    if (error->status == 0 && dsc) {
        char uuid[40];
        uuid_to_str(&dsc->uuid.u, uuid, sizeof(uuid));
        ble_lock();
        probe_add_dsc(&s_probe, uuid, dsc->handle, chr_val_handle);
        if (ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) {
            int ci = probe_chr_by_handle(&s_probe, chr_val_handle);
            if (ci >= 0) s_probe.chr[ci].cccd_handle = dsc->handle;
        }
        s_probe_rev++;
        ble_unlock();
        ESP_LOGI(TAG, "PROBE dsc %s h%u (chr h%u)", uuid, dsc->handle,
                 chr_val_handle);
    }
    if (error->status == BLE_HS_EDONE) {
        s_probe_chr_idx++;
        probe_next_dsc();
    }
    return 0;
}

static void probe_next_dsc(void)
{
    while (s_probe_chr_idx < s_probe.chr_count) {
        int idx = s_probe_chr_idx;
        probe_chr_t c;
        uint16_t end = 0xFFFF;
        ble_lock();
        c = s_probe.chr[idx];
        // Descriptor range: after value handle, before next chr / svc end.
        for (int i = 0; i < s_probe.svc_count; i++) {
            if (c.val_handle >= s_probe.svc[i].start_handle &&
                c.val_handle <= s_probe.svc[i].end_handle)
                end = s_probe.svc[i].end_handle;
        }
        for (int i = 0; i < s_probe.chr_count; i++) {
            uint16_t def = s_probe.chr[i].def_handle;
            if (def > c.val_handle && def - 1 < end) end = def - 1;
        }
        ble_unlock();
        if (c.val_handle + 1 > end) { s_probe_chr_idx++; continue; }
        int rc = ble_gattc_disc_all_dscs(s_probe_conn, c.val_handle, end,
                                         probe_dsc_cb, NULL);
        if (rc == 0) return;
        ESP_LOGW(TAG, "PROBE dsc disc chr[%d] rc=%d", idx, rc);
        s_probe_chr_idx++;
    }
    s_probe_chr_idx = 0;
    probe_next_read();
}

static int probe_chr_cb(uint16_t conn, const struct ble_gatt_error *error,
                        const struct ble_gatt_chr *chr, void *arg)
{
    (void)conn; (void)arg;
    if (error->status == 0 && chr) {
        char uuid[40], props[24];
        uuid_to_str(&chr->uuid.u, uuid, sizeof(uuid));
        probe_props(props, sizeof(props), chr->properties);
        ble_lock();
        probe_add_chr(&s_probe, uuid, chr->def_handle, chr->val_handle,
                      chr->properties);
        s_probe_rev++;
        ble_unlock();
        ESP_LOGI(TAG, "PROBE chr %s def h%u val h%u props %s", uuid,
                 chr->def_handle, chr->val_handle, props);
    }
    if (error->status == BLE_HS_EDONE) {
        s_probe_svc_idx++;
        probe_next_svc_chrs();
    }
    return 0;
}

// Discover characteristics of service s_probe_svc_idx, advancing past
// services that fail to start; then move on to descriptors.
static void probe_next_svc_chrs(void)
{
    while (s_probe_svc_idx < s_probe.svc_count) {
        probe_svc_t s;
        ble_lock();
        s = s_probe.svc[s_probe_svc_idx];
        ble_unlock();
        int rc = ble_gattc_disc_all_chrs(s_probe_conn, s.start_handle,
                                         s.end_handle, probe_chr_cb, NULL);
        if (rc == 0) return;
        ESP_LOGW(TAG, "PROBE chr disc svc[%d] rc=%d", s_probe_svc_idx, rc);
        s_probe_svc_idx++;
    }
    s_probe_chr_idx = 0;
    probe_next_dsc();
}

static int probe_svc_cb(uint16_t conn, const struct ble_gatt_error *error,
                        const struct ble_gatt_svc *svc, void *arg)
{
    (void)conn; (void)arg;
    if (error->status == 0 && svc) {
        char uuid[40];
        uuid_to_str(&svc->uuid.u, uuid, sizeof(uuid));
        ble_lock();
        probe_add_svc(&s_probe, uuid, svc->start_handle, svc->end_handle);
        s_probe_rev++;
        ble_unlock();
        ESP_LOGI(TAG, "PROBE svc %s h%u-%u", uuid, svc->start_handle,
                 svc->end_handle);
    }
    if (error->status == BLE_HS_EDONE) {
        s_probe_svc_idx = 0;
        if (s_probe.svc_count == 0) probe_finish_discovery();
        else probe_next_svc_chrs();
    }
    return 0;
}

static void probe_finish_discovery(void)
{
    ble_lock();
    s_probe.discovery_done = true;
    bool live = s_probe_conn != BLE_HS_CONN_HANDLE_NONE;
    s_probe_status = live ? PROBE_LIVE : PROBE_DISCONNECTED;
    s_probe_rev++;
    ble_unlock();
    ESP_LOGI(TAG, "PROBE discovery done: svc=%u chr=%u dsc=%u live=%d",
             s_probe.svc_count, s_probe.chr_count, s_probe.dsc_count, live);
    probe_log_table();
    ESP_LOGI(TAG, "PROBE now operate the machine with its own button; "
                  "notifications will be logged here");
}

static int probe_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_probe_conn = event->connect.conn_handle;
            s_probe_t0_ms = now_ms();
            probe_set_status(PROBE_DISCOVERING);
            ESP_LOGI(TAG, "PROBE connected handle=%u (DOT handle=%u)",
                     s_probe_conn, s_conn);
            ble_gattc_exchange_mtu(s_probe_conn, NULL, NULL);
            int rc = ble_gattc_disc_all_svcs(s_probe_conn, probe_svc_cb,
                                             NULL);
            if (rc != 0) {
                ESP_LOGW(TAG, "PROBE svc disc rc=%d", rc);
                probe_finish_discovery();
            }
        } else {
            ESP_LOGW(TAG, "PROBE connect failed status=%d",
                     event->connect.status);
            s_probe_conn = BLE_HS_CONN_HANDLE_NONE;
            probe_set_status(PROBE_ERROR);
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "PROBE disconnected reason=%d notif_total=%lu",
                 event->disconnect.reason,
                 (unsigned long)s_probe.notif_total);
        s_probe_conn = BLE_HS_CONN_HANDLE_NONE;
        if (ble_probe_status() != PROBE_IDLE)
            probe_set_status(PROBE_DISCONNECTED);
        return 0;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint8_t buf[128];
        uint16_t len = 0;
        if (ble_hs_mbuf_to_flat(event->notify_rx.om, buf, sizeof(buf),
                                &len) != 0)
            return 0;
        uint16_t handle = event->notify_rx.attr_handle;
        uint32_t t = now_ms() - s_probe_t0_ms;
        char uuid[40] = "?";
        ble_lock();
        int ci = probe_chr_by_handle(&s_probe, handle);
        if (ci >= 0) strncpy(uuid, s_probe.chr[ci].uuid, sizeof(uuid) - 1);
        probe_add_notif(&s_probe, t, handle, uuid, buf, len);
        uint32_t total = s_probe.notif_total;
        s_probe_rev++;
        ble_unlock();
        char hex[80], asc[48];
        probe_hex(hex, sizeof(hex), buf, len);
        probe_ascii(asc, sizeof(asc), buf, len);
        ESP_LOGI(TAG, "PROBE NOTIFY #%lu t=%lu.%lus %s h%u len=%u hex=%s "
                      "ascii=\"%s\"%s",
                 (unsigned long)total, (unsigned long)(t / 1000),
                 (unsigned long)((t % 1000) / 100), uuid, handle, len, hex,
                 asc, event->notify_rx.indication ? " (indicate)" : "");
        return 0;
    }
    default:
        return 0;
    }
}

bool ble_probe_start(const ble_diag_dev_t *dev)
{
    if (!s_synced || !dev) return false;
    if (ble_cera_active() || s_cera_session_active) {
        ESP_LOGW(TAG, "PROBE refused: CERA control active (mutual exclusion)");
        return false;
    }
    probe_status_t st = ble_probe_status();
    if (st == PROBE_CONNECTING || st == PROBE_DISCOVERING ||
        st == PROBE_LIVE)
        return false;
    if (s_diag_active) { // probe connect replaces the diagnostic scan
        s_diag_active = false;
        if (s_scanning) {
            ble_gap_disc_cancel();
            s_scanning = false;
        }
    }
    char addr[18];
    snprintf(addr, sizeof(addr), "%02X:%02X:%02X:%02X:%02X:%02X",
             dev->addr[5], dev->addr[4], dev->addr[3], dev->addr[2],
             dev->addr[1], dev->addr[0]);
    ble_lock();
    probe_result_init(&s_probe, dev->name, addr);
    s_probe_status = PROBE_CONNECTING;
    s_probe_rev++;
    ble_unlock();
    s_probe_svc_idx = 0;
    s_probe_chr_idx = 0;
    ble_addr_t peer = { .type = dev->addr_type };
    memcpy(peer.val, dev->addr, 6);
    ESP_LOGI(TAG, "PROBE connecting to '%s' %s type=%u (read-only)",
             dev->name, addr, dev->addr_type);
    int rc = ble_gap_connect(s_own_addr_type, &peer, 10000, NULL,
                             probe_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "PROBE connect start failed rc=%d", rc);
        probe_set_status(PROBE_ERROR);
        return false;
    }
    return true;
}

void ble_probe_stop(void)
{
    if (s_probe_conn != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "PROBE stop: terminating link");
        ble_gap_terminate(s_probe_conn, BLE_ERR_REM_USER_CONN_TERM);
        // DISCONNECT event flips status; mark idle so it stays quiet.
        probe_set_status(PROBE_IDLE);
    } else if (ble_probe_status() == PROBE_CONNECTING) {
        ble_gap_conn_cancel();
        probe_set_status(PROBE_IDLE);
    }
}

// ------------------------------------------------- CERA58 control transport
// Second BLE link for real machine control (policy in cera_control.c).
// Discovery mirrors the DOT's FFF0 walk but into CERA-only globals, and
// deliberately does NOT subscribe on its own: cera_control waits out the
// machine's ~4 s settle first, then calls ble_cera_subscribe().
#define CERA_SERVICE_UUID 0xFFF0
#define CERA_NOTIFY_UUID  0xFFF1
#define CERA_WRITE_UUID   0xFFF2

static void cera_clear_link(void)
{
    s_cera_conn = BLE_HS_CONN_HANDLE_NONE;
    s_cera_connecting = false;
    s_cera_svc_start = s_cera_svc_end = 0;
    s_cera_notify_handle = s_cera_write_handle = s_cera_cccd_handle = 0;
    s_cera_discovered = false;
    s_cera_subscribed = false;
}

static int cera_dsc_cb(uint16_t conn, const struct ble_gatt_error *error,
                       uint16_t chr_val_handle,
                       const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)chr_val_handle;
    (void)arg;
    if (conn != s_cera_conn) return 0; // stale callback from a dead link
    if (error->status == 0 && dsc &&
        ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) {
        s_cera_cccd_handle = dsc->handle;
    }
    if (error->status == BLE_HS_EDONE) {
        if (s_cera_cccd_handle && s_cera_notify_handle &&
            s_cera_write_handle) {
            s_cera_discovered = true;
            ESP_LOGI(TAG, "CERA discovered notify h%u write h%u cccd h%u",
                     s_cera_notify_handle, s_cera_write_handle,
                     s_cera_cccd_handle);
            cera_emit(BLE_CERA_EVT_DISCOVERED, 0, NULL, 0);
        } else {
            ESP_LOGW(TAG, "CERA no CCCD/FFF1/FFF2 (notify=%u write=%u cccd=%u)",
                     s_cera_notify_handle, s_cera_write_handle,
                     s_cera_cccd_handle);
            cera_emit(BLE_CERA_EVT_DISCOVERED, -1, NULL, 0);
        }
    }
    return 0;
}

static int cera_chr_cb(uint16_t conn, const struct ble_gatt_error *error,
                       const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (conn != s_cera_conn) return 0;
    if (error->status == 0 && chr) {
        uint16_t uuid = ble_uuid_u16(&chr->uuid.u);
        if (uuid == CERA_NOTIFY_UUID) s_cera_notify_handle = chr->val_handle;
        if (uuid == CERA_WRITE_UUID) s_cera_write_handle = chr->val_handle;
        ESP_LOGI(TAG, "CERA chr uuid=%04x val_handle=%u props=%02x", uuid,
                 chr->val_handle, chr->properties);
    }
    if (error->status == BLE_HS_EDONE) {
        if (s_cera_notify_handle && s_cera_write_handle) {
            int rc = ble_gattc_disc_all_dscs(conn, s_cera_notify_handle,
                                             s_cera_svc_end, cera_dsc_cb,
                                             NULL);
            if (rc != 0) cera_emit(BLE_CERA_EVT_DISCOVERED, rc, NULL, 0);
        } else {
            ESP_LOGW(TAG, "CERA FFF1/FFF2 not found (notify=%u write=%u)",
                     s_cera_notify_handle, s_cera_write_handle);
            cera_emit(BLE_CERA_EVT_DISCOVERED, -2, NULL, 0);
        }
    }
    return 0;
}

static int cera_svc_cb(uint16_t conn, const struct ble_gatt_error *error,
                       const struct ble_gatt_svc *svc, void *arg)
{
    (void)arg;
    if (conn != s_cera_conn) return 0;
    if (error->status == 0 && svc) {
        s_cera_svc_start = svc->start_handle;
        s_cera_svc_end = svc->end_handle;
        ESP_LOGI(TAG, "CERA svc FFF0 handles %u..%u", s_cera_svc_start,
                 s_cera_svc_end);
    }
    if (error->status == BLE_HS_EDONE) {
        if (s_cera_svc_start) {
            int rc = ble_gattc_disc_all_chrs(conn, s_cera_svc_start,
                                             s_cera_svc_end, cera_chr_cb,
                                             NULL);
            if (rc != 0) cera_emit(BLE_CERA_EVT_DISCOVERED, rc, NULL, 0);
        } else {
            ESP_LOGW(TAG, "CERA service FFF0 not found");
            cera_emit(BLE_CERA_EVT_DISCOVERED, -3, NULL, 0);
        }
    }
    return 0;
}

static int cera_sub_cb(uint16_t conn, const struct ble_gatt_error *error,
                       struct ble_gatt_attr *attr, void *arg)
{
    (void)attr;
    (void)arg;
    if (conn != s_cera_conn) return 0;
    if (error->status == 0) s_cera_subscribed = true;
    ESP_LOGI(TAG, "CERA subscribe FFF1 status=%d", error->status);
    cera_emit(BLE_CERA_EVT_SUBSCRIBED, error->status, NULL, 0);
    return 0;
}

static int cera_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        s_cera_connecting = false;
        if (event->connect.status == 0) {
            s_cera_conn = event->connect.conn_handle;
            s_cera_svc_start = s_cera_svc_end = 0;
            s_cera_notify_handle = s_cera_write_handle = 0;
            s_cera_cccd_handle = 0;
            s_cera_discovered = false;
            s_cera_subscribed = false;
            ESP_LOGI(TAG, "CERA connected handle=%u (DOT handle=%u) '%s'",
                     s_cera_conn, s_conn, s_cera_peer_name);
            if (s_cera_conn == s_conn || s_cera_conn == s_probe_conn)
                ESP_LOGE(TAG, "CERA conn handle collides with DOT/probe!");
            // v5.16: NO GATT traffic yet (no MTU exchange, no
            // discovery). CeraLib/vendor leave the link quiet for
            // ~4 s; early ATT traffic makes the machine go silent.
            // cera_control calls ble_cera_discover() after settle.
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(s_cera_conn, &desc) == 0)
                ESP_LOGI(TAG, "CERA conn params itvl=%u latency=%u "
                              "supervision=%u mtu=%u",
                         desc.conn_itvl, desc.conn_latency,
                         desc.supervision_timeout,
                         ble_att_mtu(s_cera_conn));
            cera_emit(BLE_CERA_EVT_CONNECTED, 0,
                      (const uint8_t *)s_cera_peer_name,
                      (uint16_t)strlen(s_cera_peer_name));
        } else {
            ESP_LOGW(TAG, "CERA connect failed status=%d",
                     event->connect.status);
            cera_clear_link();
            cera_emit(BLE_CERA_EVT_CONNECT_FAILED, event->connect.status,
                      NULL, 0);
        }
        return 0;
    case BLE_GAP_EVENT_CONN_UPDATE_REQ: {
        // Machine-initiated (we never request an update). During
        // session establishment reject it so no parameter change
        // lands mid-handshake; after READY accept as before.
        const struct ble_gap_upd_params *pp =
            event->conn_update_req.peer_params;
        ESP_LOGI(TAG, "CERA conn update req itvl=%u-%u latency=%u "
                      "supervision=%u session_active=%d",
                 pp->itvl_min, pp->itvl_max, pp->latency,
                 pp->supervision_timeout, s_cera_session_active);
        if (s_cera_session_active) {
            ESP_LOGW(TAG, "CERA conn update rejected during handshake");
            return BLE_ERR_CONN_PARMS; // 0x3b unacceptable params
        }
        *event->conn_update_req.self_params = *pp;
        return 0;
    }
    case BLE_GAP_EVENT_CONN_UPDATE:
        ESP_LOGI(TAG, "CERA conn update status=%d",
                 event->conn_update.status);
        return 0;
    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "CERA MTU=%u", event->mtu.value);
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "CERA disconnected reason=%d", event->disconnect.reason);
        cera_clear_link();
        cera_emit(BLE_CERA_EVT_DISCONNECTED, event->disconnect.reason,
                  NULL, 0);
        return 0;
    case BLE_GAP_EVENT_NOTIFY_RX: {
        // Per-connection callback, but verify handle identity anyway:
        // only the CERA link's FFF1 may reach the control layer.
        if (event->notify_rx.conn_handle != s_cera_conn ||
            (s_cera_notify_handle &&
             event->notify_rx.attr_handle != s_cera_notify_handle)) {
            ESP_LOGW(TAG, "CERA notify dropped: conn=%u attr=%u",
                     event->notify_rx.conn_handle,
                     event->notify_rx.attr_handle);
            return 0;
        }
        uint8_t buf[96];
        uint16_t len = 0;
        if (ble_hs_mbuf_to_flat(event->notify_rx.om, buf, sizeof(buf),
                                &len) == 0 && len > 0) {
            cera_emit(BLE_CERA_EVT_NOTIFY, 0, buf, len);
        }
        return 0;
    }
    default:
        return 0;
    }
}

// Stop whatever else could own the second link / the scan.
static void cera_preempt_others(void)
{
    if (s_diag_active) {
        s_diag_active = false;
        ESP_LOGI(TAG, "CERA: diagnostic scan stopped");
    }
    probe_status_t pst = ble_probe_status();
    if (pst == PROBE_CONNECTING || pst == PROBE_DISCOVERING ||
        pst == PROBE_LIVE) {
        ESP_LOGI(TAG, "CERA: stopping read-only probe (mutual exclusion)");
        ble_probe_stop();
    }
    // Scan left running on purpose: ble_cera_scan_start() reuses it
    // (cancel+restart races with EALREADY, v5.7). Direct connect
    // cancels it in ble_cera_connect_addr().
}

static bool cera_begin_connect(const ble_addr_t *peer, const char *name)
{
    memcpy(s_cera_peer_addr, peer->val, 6);
    s_cera_peer_addr_type = peer->type;
    strncpy(s_cera_peer_name, name ? name : "",
            sizeof(s_cera_peer_name) - 1);
    s_cera_peer_name[sizeof(s_cera_peer_name) - 1] = '\0';
    s_cera_connecting = true;
    ESP_LOGI(TAG, "CERA connecting to '%s' %02X:%02X:%02X:%02X:%02X:%02X "
                  "type=%u (DOT handle=%u)",
             s_cera_peer_name, peer->val[5], peer->val[4], peer->val[3],
             peer->val[2], peer->val[1], peer->val[0], peer->type, s_conn);
    // v5.19: connect with exactly the params the machine itself
    // requests ~0.7 s after subscribe (log: itvl_min=itvl_max=10,
    // latency=0, supervision=500). We never call
    // ble_gap_update_params(); that update is machine-initiated
    // (L2CAP conn-param request, auto-accepted by our callback
    // returning 0) and it overlapped the handshake commands.
    // Starting at 12.5 ms should remove the update entirely.
    struct ble_gap_conn_params cp = {0};
    cp.scan_itvl = 0x0030;
    cp.scan_window = 0x0030;
    cp.itvl_min = 10;  // 12.5 ms, machine's own request
    cp.itvl_max = 10;
    cp.latency = 0;
    cp.supervision_timeout = 500; // 5 s, machine's own request
    int rc = ble_gap_connect(s_own_addr_type, peer, 10000, &cp,
                             cera_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "CERA connect start failed rc=%d", rc);
        s_cera_connecting = false;
        return false;
    }
    cera_emit(BLE_CERA_EVT_CONNECTING, 0,
              (const uint8_t *)s_cera_peer_name,
              (uint16_t)strlen(s_cera_peer_name));
    return true;
}

static bool cera_scan_found(const struct ble_gap_disc_desc *disc,
                            const char *name)
{
    ESP_LOGI(TAG, "CERA found '%s' rssi=%d", name, disc->rssi);
    s_cera_scanning = false;
    if (s_scanning) {
        ble_gap_disc_cancel();
        s_scanning = false;
    }
    if (!cera_begin_connect(&disc->addr, name)) {
        cera_emit(BLE_CERA_EVT_CONNECT_FAILED, -1, NULL, 0);
        return false;
    }
    return true;
}

void ble_cera_set_handler(ble_cera_handler_t handler, void *arg)
{
    s_cera_handler = handler;
    s_cera_handler_arg = arg;
}

bool ble_cera_ble_ready(void) { return s_synced; }

bool ble_cera_active(void)
{
    return s_cera_scanning || s_cera_connecting ||
           s_cera_conn != BLE_HS_CONN_HANDLE_NONE;
}

bool ble_cera_link_up(void)
{
    return s_cera_conn != BLE_HS_CONN_HANDLE_NONE;
}

bool ble_cera_scan_start(void)
{
    if (!s_synced || ble_cera_active()) return false;
    cera_preempt_others();
    s_cera_fallback_valid = false;
    s_cera_scan_start_us = esp_timer_get_time();
    ble_lock();
    s_diag_count = 0;
    memset(s_diag_devs, 0, sizeof(s_diag_devs));
    ble_unlock();
    if (s_scanning) { // reuse running active scan, see diag_start
        s_cera_scanning = true;
        ESP_LOGI(TAG, "CERA scanning (reusing running scan)...");
        return true;
    }
    struct ble_gap_disc_params params = {0};
    params.passive = 0;           // active: get scan-response name
    params.filter_duplicates = 0; // name may only appear in scan response
    params.itvl = 0x0060;
    params.window = 0x0060; // v5.8 100% duty
    s_cera_scanning = true;
    int rc = ble_gap_disc(s_own_addr_type, BLE_HS_FOREVER, &params,
                          gap_event, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "CERA scan start failed rc=%d", rc);
        s_cera_scanning = false;
        return false;
    }
    s_scanning = true;
    ESP_LOGI(TAG, "CERA scanning for PCM03S/CERA advertisement...");
    return true;
}

bool ble_cera_connect_addr(const uint8_t addr[6], uint8_t addr_type,
                           const char *name)
{
    if (!s_synced || !addr || ble_cera_active()) return false;
    cera_preempt_others();
    if (s_scanning) {
        ble_gap_disc_cancel();
        s_scanning = false;
    }
    ble_addr_t peer = { .type = addr_type };
    memcpy(peer.val, addr, 6);
    return cera_begin_connect(&peer, name);
}

bool ble_cera_discover(void)
{
    if (s_cera_conn == BLE_HS_CONN_HANDLE_NONE) return false;
    ble_uuid16_t uuid = BLE_UUID16_INIT(CERA_SERVICE_UUID);
    int rc = ble_gattc_disc_svc_by_uuid(s_cera_conn, &uuid.u,
                                        cera_svc_cb, NULL);
    ESP_LOGI(TAG, "CERA discovery start rc=%d", rc);
    return rc == 0;
}

bool ble_cera_subscribe(void)
{
    if (s_cera_conn == BLE_HS_CONN_HANDLE_NONE || !s_cera_discovered ||
        s_cera_cccd_handle == 0)
        return false;
    const uint8_t enable[2] = {0x01, 0x00};
    int rc = ble_gattc_write_flat(s_cera_conn, s_cera_cccd_handle, enable,
                                  2, cera_sub_cb, NULL);
    ESP_LOGI(TAG, "CERA subscribe CCCD handle=%u rc=%d", s_cera_cccd_handle,
             rc);
    return rc == 0;
}

bool ble_cera_write(const uint8_t *frame, size_t len)
{
    if (!frame || len == 0) return false;
    if (s_cera_conn == BLE_HS_CONN_HANDLE_NONE || !s_cera_subscribed ||
        s_cera_write_handle == 0)
        return false;
    // Hard guarantee: commands can only ever go to the machine's own
    // connection, never to the scale (same FFF2 UUID, different conn).
    if (s_cera_conn == s_conn || s_cera_conn == s_probe_conn) {
        ESP_LOGE(TAG, "CERA write refused: conn handle collides with "
                      "DOT/probe");
        return false;
    }
    int rc = ble_gattc_write_no_rsp_flat(s_cera_conn, s_cera_write_handle,
                                         frame, len);
    if (rc != 0) ESP_LOGW(TAG, "CERA write failed rc=%d", rc);
    return rc == 0;
}

void ble_cera_disconnect(void)
{
    if (s_cera_scanning) {
        s_cera_scanning = false;
        if (s_scanning) {
            ble_gap_disc_cancel();
            s_scanning = false;
        }
        ESP_LOGI(TAG, "CERA scan stopped");
    }
    if (s_cera_conn != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "CERA terminating link handle=%u", s_cera_conn);
        ble_gap_terminate(s_cera_conn, BLE_ERR_REM_USER_CONN_TERM);
        // DISCONNECT event clears state and notifies cera_control.
    } else if (s_cera_connecting) {
        // ble_gap_conn_cancel() cancels the pending connect; DOT
        // auto-connect is paused during a CERA session, so the pending
        // connect can only be ours. Guard anyway.
        ble_scale_snapshot_t snap;
        ble_scale_snapshot(&snap);
        if (snap.status != BLE_SCALE_CONNECTING) {
            ESP_LOGI(TAG, "CERA cancelling pending connect");
            ble_gap_conn_cancel();
        } else {
            ESP_LOGW(TAG, "CERA pending connect not cancelled: DOT also "
                          "connecting");
        }
        s_cera_connecting = false;
    }
}

void ble_cera_peer_info(uint8_t addr_out[6], uint8_t *addr_type_out,
                        char *name_out, size_t name_cap)
{
    if (addr_out) memcpy(addr_out, s_cera_peer_addr, 6);
    if (addr_type_out) *addr_type_out = s_cera_peer_addr_type;
    if (name_out && name_cap) {
        strncpy(name_out, s_cera_peer_name, name_cap - 1);
        name_out[name_cap - 1] = '\0';
    }
}

void ble_cera_set_session_active(bool active)
{
    s_cera_session_active = active;
    // v5.7: keep the scan running; gap_event routes packets by flag
    // (CERA scan / session pause) and ble_cera_scan_start() reuses it.
    // Cancelling here raced the immediate restart (EALREADY).
    if (!active) s_next_scan_us = esp_timer_get_time() + 300000;
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "addr setup failed rc=%d", rc);
        set_status(BLE_SCALE_ERROR, rc);
        return;
    }
    s_synced = true;
    start_scan();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "nimble reset reason=%d", reason);
    s_synced = false;
    s_scanning = false;
    s_conn = BLE_HS_CONN_HANDLE_NONE;
    s_probe_conn = BLE_HS_CONN_HANDLE_NONE;
    bool cera_was_active = ble_cera_active();
    s_cera_scanning = false;
    cera_clear_link();
    if (cera_was_active)
        cera_emit(BLE_CERA_EVT_DISCONNECTED, reason, NULL, 0);
    if (s_probe_status == PROBE_CONNECTING ||
        s_probe_status == PROBE_DISCOVERING || s_probe_status == PROBE_LIVE)
        s_probe_status = PROBE_DISCONNECTED;
    set_status(BLE_SCALE_ERROR, reason);
    s_next_scan_us = esp_timer_get_time() + 1000000;
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_scale_start(void)
{
    ble_scale_early_init();
    if (!s_lock) return ESP_ERR_NO_MEM;
    tm_parser_init(&s_parser);

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) return err;

    // Central-only build: no GAP/GATT server services (peripheral role off).
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    // v5.25: whitelist DOT stayed silent unbonded (notify=0), so
    // enable bonding: Just Works (no IO), no MITM, Secure
    // Connections on, keys persisted in NVS (NVS_PERSIST) so the
    // scale recognises us on later connections. CERA machine does
    // not request security; this only affects links we initiate
    // security on (DOT).
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_our_key_dist =
        BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist =
        BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_store_config_init();

    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

// CERA58 control layer — see cera_control.h for the contract.
//
// On-device (ESP_PLATFORM) this runs a dedicated task implementing the
// CeraLib client.py connection policy against the ble_cera_* transport
// in ble_scale.c. Off-device it is a no-op stub so host tests that link
// cera_control.c keep working (not connected, commands refused).
#include "cera_control.h"

#include <string.h>

static void snapshot_defaults(cera_snapshot_t *out)
{
    memset(out, 0, sizeof(*out));
    out->link_state = CERA_LINK_IDLE;
    out->water_temp_c = -1;
    out->machine_state = CERA_STATE_UNKNOWN;
    out->machine_state_raw = -1;
    out->battery_raw = -1;
    out->running_mode = -1;
    out->target_c = -1;
    out->ext_seconds = -1;
    out->last_cmd = -1;
    out->heartbeat_age_ms = UINT32_MAX;
}

#ifndef ESP_PLATFORM
// ------------------------------------------------------------- host stub
void cera_init(void) {}
bool cera_connect_start(void) { return false; }
bool cera_connect_addr(const uint8_t addr[6], uint8_t addr_type,
                       const char *name)
{
    (void)addr; (void)addr_type; (void)name;
    return false;
}
void cera_disconnect(void) {}
void cera_snapshot(cera_snapshot_t *out) { snapshot_defaults(out); }
bool cera_connected(void) { return false; }
int cera_water_temp_c(void) { return -1; }
cera_state_t cera_state(void) { return CERA_STATE_UNKNOWN; }
int cera_pressure_bar_tenths(void) { return -1; }
uint32_t cera_run_ms(void) { return 0; }
bool cera_telemetry(cera_telemetry_t *out) { (void)out; return false; }
bool cera_set_temp_c(int temp_c) { (void)temp_c; return false; }
bool cera_set_flow_level(int level) { (void)level; return false; }
bool cera_apply_settings(int flow, int presoak_s, int standstill_s,
                         int ext_seconds)
{
    (void)flow; (void)presoak_s; (void)standstill_s; (void)ext_seconds;
    return false;
}
bool cera_start_mode(cera_brew_mode_t mode) { (void)mode; return false; }
bool cera_start_heating(void) { return false; }
bool cera_start_brew(void) { return false; }
bool cera_dispense_empty_cup(void) { return false; }
bool cera_stop(void) { return false; }

#else // ESP_PLATFORM
#include "ble_scale.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static const char *TAG = "cera_ctrl";

// Connection policy, mirroring CeraLib client.py (measured quirks).
#define CERA_MAX_ATTEMPTS     4
#define CERA_SETTLE_MS        4000 // v5.16: back to CeraLib 4s; 1s (v5.15) made machine go silent, 15 attempts on device
#define CERA_PRE_HANDSHAKE_MS 700  // v5.16: vendor pauses ~0.7s before first cmd
#define CERA_REPLY_TIMEOUT_MS 500  // v5.16: vendor re-sends after ~0.4s; 300ms resends may confuse
#define CERA_SEND_TRIES       3    // initial send + 2 re-sends
#define CERA_SCAN_TIMEOUT_MS  20000
#define CERA_CONNECT_TIMEOUT_MS 12000
#define CERA_DISCOVER_TIMEOUT_MS 3000
#define CERA_SUBSCRIBE_TIMEOUT_MS 3000
#define CERA_HEARTBEAT_WAIT_MS 1000 // v5.18: reverted to v5.16; 300ms resends
                                    // (v5.17) made it worse on device
                                    // (13 attempts vs 3 on v5.16) -- frequent
                                    // 0x00 writes likely prolong machine silence
#define CERA_HEARTBEAT_TRIES   8    // v5.19: 8x1000ms = 8s budget; v5.18 attempt4
                                    // handshake all OK but no heartbeat in 3s,
                                    // next attempt succeeded -- don't tear down
                                    // a live link early (interval stays 1s,
                                    // dense resends hurt in v5.17)
#define CERA_BLE_READY_WAIT_MS 10000

// Internal last_error codes (NimBLE statuses are passed through as-is).
#define CERA_ERR_TIMEOUT   (-100)
#define CERA_ERR_LINK_DOWN (-101)
#define CERA_ERR_ABORTED   (-102)
#define CERA_ERR_REJECTED  (-103)
#define CERA_ERR_WRITE     (-104)
#define CERA_ERR_NO_DEVICE (-105)
#define CERA_ERR_NOT_READY (-106)

typedef enum {
    CMD_SET_TEMP = 0,
    CMD_APPLY_SETTINGS,
    CMD_START_MODE,
} cmd_type_t;

#define APPLY_FLOW       (1 << 0)
#define APPLY_PRESOAK    (1 << 1)
#define APPLY_STANDSTILL (1 << 2)
#define APPLY_EXT        (1 << 3)
#define APPLY_ALL (APPLY_FLOW | APPLY_PRESOAK | APPLY_STANDSTILL | APPLY_EXT)

typedef struct {
    cmd_type_t type;
    int a, b, c, d;   // temp / flow,presoak,standstill,ext / mode
    uint8_t apply_mask;
    uint32_t epoch;   // v5.12: stop epoch at enqueue; stale = dropped
} cmd_item_t;

typedef struct {
    bool by_addr;
    uint8_t addr[6];
    uint8_t addr_type;
    char name[24];
} connect_req_t;

typedef struct {
    ble_cera_evt_t evt;
    int status;
    uint16_t len;
    uint8_t data[96]; // notifications are 20 B fragments; headroom for MTU
} evt_item_t;

static SemaphoreHandle_t s_lock;
static QueueHandle_t s_cmd_queue;
static QueueHandle_t s_req_queue;
static QueueHandle_t s_evt_queue;
static bool s_started;
static cera_snapshot_t s_snap;
static volatile bool s_stop_pending;        // priority stop, see cera_stop()
// v5.12 SAFETY: every cera_stop() bumps this epoch. Commands queued
// before the stop (params / start-mode still waiting behind a slow
// settings write) carry the old epoch and are dropped by the control
// task instead of executing after the stop — that residue restarted
// the machine seconds after a manual stop (user report, v5.11).
static volatile uint32_t s_cmd_epoch;
static volatile bool s_disconnect_req;      // set by cera_disconnect()
static volatile uint32_t s_evt_dropped;

// Task-only state (control task; no lock needed).
static bool s_link_down;          // DISCONNECTED/CONNECT_FAILED this attempt
static int s_link_fail_status;
static int s_discovered_status;   // INT32_MIN pending, 0 ok, <0 failed
static int s_subscribed_status;
static int16_t s_wait_cmd = -1;   // cmd whose reply exec_request awaits
static bool s_reply_have;
static size_t s_reply_len;
static uint8_t s_reply_payload[64];
static bool s_executing_stop;
static bool s_hb_this_conn;
static uint32_t s_hb_count_attempt;
// Reassembly buffers are ~512 B each: static, never on the task stack.
static cera_reassembler_t s_reasm;
static cera_message_t s_msg;

// Guarded by s_lock (read by snapshot getters).
static uint32_t s_last_hb_ms;
static bool s_have_hb;
static uint32_t s_running_since_ms;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void lock(void) { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }

static void set_link(cera_link_state_t state, uint8_t attempt)
{
    lock();
    s_snap.link_state = state;
    if (attempt) s_snap.attempt = attempt;
    unlock();
}

static void set_error(int code, const char *text)
{
    lock();
    s_snap.last_error = code;
    strncpy(s_snap.last_error_text, text ? text : "",
            sizeof(s_snap.last_error_text) - 1);
    s_snap.last_error_text[sizeof(s_snap.last_error_text) - 1] = '\0';
    unlock();
}

static void clear_error(void) { set_error(0, ""); }

// ---------------------------------------------------------- event intake
// Runs in the NimBLE host task: copy + post only, never block.
static void transport_handler(ble_cera_evt_t evt, int status,
                              const uint8_t *data, uint16_t len, void *arg)
{
    (void)arg;
    evt_item_t item;
    item.evt = evt;
    item.status = status;
    item.len = len > sizeof(item.data) ? sizeof(item.data) : len;
    if (data && item.len) memcpy(item.data, data, item.len);
    if (xQueueSend(s_evt_queue, &item, 0) != pdTRUE) s_evt_dropped++;
}

static cera_state_t map_state(uint8_t raw)
{
    switch (raw) {
    case CERA_HEARTBEAT_IDLE: return CERA_STATE_IDLE;
    case CERA_HEARTBEAT_HEAT_ONLY: return CERA_STATE_HEATING;
    case CERA_HEARTBEAT_HEAT_AND_EXTRACT: return CERA_STATE_BREWING;
    case CERA_HEARTBEAT_EXTRACT_ONLY: return CERA_STATE_DISPENSING;
    default: return CERA_STATE_UNKNOWN;
    }
}

static void on_heartbeat(const uint8_t *payload, size_t len)
{
    cera_heartbeat_t hb;
    if (!cera_heartbeat_parse(payload, len, &hb)) {
        lock();
        s_snap.bad_frame_count++;
        unlock();
        ESP_LOGW(TAG, "heartbeat parse failed len=%u", (unsigned)len);
        return;
    }
    cera_brew_mode_t mode;
    bool running = cera_heartbeat_state_to_brew_mode(hb.state, &mode);
    uint32_t now = now_ms();
    bool state_changed;
    lock();
    state_changed = s_snap.machine_state_raw != hb.state;
    bool was_running = s_snap.running;
    s_snap.water_temp_c = hb.temp_c;
    s_snap.machine_state_raw = hb.state;
    s_snap.machine_state = map_state(hb.state);
    s_snap.battery_raw = hb.battery_raw;
    s_snap.running = running;
    s_snap.running_mode = running ? (int8_t)mode : -1;
    if (running && !was_running) s_running_since_ms = now;
    s_last_hb_ms = now;
    s_have_hb = true;
    unlock();
    s_hb_this_conn = true;
    s_hb_count_attempt++;
    if (state_changed)
        ESP_LOGI(TAG, "heartbeat state=%u temp=%uC battery_raw=%u running=%d",
                 hb.state, hb.temp_c, hb.battery_raw, running);
    // Heartbeats are also the reply to a 0x00 status request.
    if (s_wait_cmd == CERA_CMD_STATUS && !s_reply_have) {
        size_t n = len < sizeof(s_reply_payload) ? len
                                                 : sizeof(s_reply_payload);
        memcpy(s_reply_payload, payload, n);
        s_reply_len = n;
        s_reply_have = true;
    }
}

static void on_notify(const uint8_t *data, uint16_t len)
{
    cera_reassembly_result_t r =
        cera_reassembler_feed(&s_reasm, data, len, &s_msg);
    if (r == CERA_REASSEMBLY_ERROR) {
        lock();
        uint32_t bad = ++s_snap.bad_frame_count;
        unlock();
        if (bad == 1 || bad % 10 == 0)
            ESP_LOGW(TAG, "bad frame dropped (total %lu) len=%u",
                     (unsigned long)bad, len);
        return;
    }
    if (r == CERA_REASSEMBLY_INCOMPLETE) return; // fragment stored
    if (s_msg.dir != CERA_DIR_FROM_MACHINE) {
        lock();
        s_snap.bad_frame_count++;
        unlock();
        ESP_LOGW(TAG, "frame with wrong dir 0x%02x dropped", s_msg.dir);
        return;
    }
    if (s_msg.cmd == CERA_CMD_STATUS) {
        on_heartbeat(s_msg.payload, s_msg.payload_len);
        return;
    }
    if (s_wait_cmd == s_msg.cmd && !s_reply_have) {
        size_t n = s_msg.payload_len < sizeof(s_reply_payload)
                       ? s_msg.payload_len : sizeof(s_reply_payload);
        memcpy(s_reply_payload, s_msg.payload, n);
        s_reply_len = n;
        s_reply_have = true;
        return;
    }
    ESP_LOGI(TAG, "unexpected reply cmd=0x%02x len=%u (waiting for %d)",
             s_msg.cmd, (unsigned)s_msg.payload_len, s_wait_cmd);
}

static void process_event(const evt_item_t *item)
{
    switch (item->evt) {
    case BLE_CERA_EVT_CONNECTING: {
        lock();
        s_snap.link_state = CERA_LINK_CONNECTING;
        unlock();
        uint8_t addr[6], type;
        char name[24];
        ble_cera_peer_info(addr, &type, name, sizeof(name));
        lock();
        memcpy(s_snap.peer_addr, addr, 6);
        s_snap.peer_addr_type = type;
        strncpy(s_snap.peer_name, name, sizeof(s_snap.peer_name) - 1);
        s_snap.peer_name[sizeof(s_snap.peer_name) - 1] = '\0';
        unlock();
        break;
    }
    case BLE_CERA_EVT_CONNECTED: {
        uint8_t addr[6], type;
        char name[24];
        ble_cera_peer_info(addr, &type, name, sizeof(name));
        lock();
        s_snap.link_up = true;
        memcpy(s_snap.peer_addr, addr, 6);
        s_snap.peer_addr_type = type;
        if (name[0]) {
            strncpy(s_snap.peer_name, name, sizeof(s_snap.peer_name) - 1);
            s_snap.peer_name[sizeof(s_snap.peer_name) - 1] = '\0';
        }
        if (s_snap.link_state == CERA_LINK_CONNECTING ||
            s_snap.link_state == CERA_LINK_SCANNING)
            s_snap.link_state = CERA_LINK_HANDSHAKE;
        unlock();
        break;
    }
    case BLE_CERA_EVT_CONNECT_FAILED:
        s_link_down = true;
        s_link_fail_status = item->status;
        lock();
        s_snap.link_up = false;
        unlock();
        break;
    case BLE_CERA_EVT_DISCONNECTED: {
        bool was_running, was_connected;
        lock();
        was_running = s_snap.running ||
                      (s_snap.connected && s_snap.running_mode >= 0);
        was_connected = s_snap.connected;
        s_snap.link_up = false;
        s_snap.connected = false;
        if (was_running) s_snap.disconnected_while_running = true;
        if (s_snap.link_state == CERA_LINK_READY)
            s_snap.link_state = CERA_LINK_DISCONNECTED;
        unlock();
        s_link_down = true;
        s_link_fail_status = item->status;
        s_hb_this_conn = false;
        if (was_running)
            ESP_LOGW(TAG, "link lost while machine running (reason=%d): "
                          "machine may keep running, BLE stop unavailable",
                     item->status);
        else if (was_connected)
            ESP_LOGI(TAG, "link disconnected reason=%d", item->status);
        break;
    }
    case BLE_CERA_EVT_DISCOVERED:
        s_discovered_status = item->status;
        break;
    case BLE_CERA_EVT_SUBSCRIBED:
        s_subscribed_status = item->status;
        break;
    case BLE_CERA_EVT_NOTIFY:
        on_notify(item->data, item->len);
        break;
    }
}

static void drain_events(void)
{
    evt_item_t item;
    while (xQueueReceive(s_evt_queue, &item, 0) == pdTRUE)
        process_event(&item);
}

// ------------------------------------------------------------ primitives
typedef enum {
    REQ_OK = 0,
    REQ_TIMEOUT,
    REQ_LINK_DOWN,
    REQ_ABORTED, // stop priority / disconnect request
    REQ_WRITE_FAIL,
} req_result_t;

// Send one command and wait for the reply with the same cmd byte,
// re-sending on timeout (vendor-app behaviour). Heartbeats arriving
// meanwhile still update the snapshot. reply may be NULL.
static req_result_t exec_request(uint8_t cmd, const uint8_t *payload,
                                 size_t payload_len, uint32_t timeout_ms,
                                 int tries, uint8_t *reply,
                                 size_t *reply_len)
{
    uint8_t frame[32];
    size_t frame_len = cera_frame_encode(cmd, payload, payload_len, frame,
                                         sizeof(frame));
    if (frame_len == 0) return REQ_WRITE_FAIL;
    for (int attempt = 1; attempt <= tries; attempt++) {
        if (s_link_down || !ble_cera_link_up()) return REQ_LINK_DOWN;
        s_wait_cmd = cmd;
        s_reply_have = false;
        s_reply_len = 0;
        ESP_LOGI(TAG, "TX cmd=0x%02x try %d/%d payload=%02x %02x %02x %02x",
                 cmd, attempt, tries,
                 payload_len > 0 ? payload[0] : 0,
                 payload_len > 1 ? payload[1] : 0,
                 payload_len > 2 ? payload[2] : 0,
                 payload_len > 3 ? payload[3] : 0);
        if (!ble_cera_write(frame, frame_len)) {
            s_wait_cmd = -1;
            if (!ble_cera_link_up()) return REQ_LINK_DOWN;
            ESP_LOGW(TAG, "TX cmd=0x%02x write refused", cmd);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        uint32_t deadline = now_ms() + timeout_ms;
        while ((int32_t)(deadline - now_ms()) > 0) {
            drain_events();
            if (s_reply_have) {
                s_wait_cmd = -1;
                if (reply && reply_len) {
                    memcpy(reply, s_reply_payload, s_reply_len);
                    *reply_len = s_reply_len;
                }
                if (cmd != CERA_CMD_STATUS)
                    ESP_LOGI(TAG, "RX cmd=0x%02x len=%u", cmd,
                             (unsigned)s_reply_len);
                return REQ_OK;
            }
            if (s_link_down) { s_wait_cmd = -1; return REQ_LINK_DOWN; }
            if (s_disconnect_req) { s_wait_cmd = -1; return REQ_ABORTED; }
            if (s_stop_pending && !s_executing_stop) {
                s_wait_cmd = -1;
                ESP_LOGI(TAG, "cmd=0x%02x aborted: stop takes priority", cmd);
                return REQ_ABORTED;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        s_wait_cmd = -1;
        ESP_LOGW(TAG, "no reply to cmd=0x%02x within %lu ms (try %d/%d)",
                 cmd, (unsigned long)timeout_ms, attempt, tries);
    }
    return REQ_TIMEOUT;
}

static bool ack_ok(const uint8_t *reply, size_t len)
{
    return len >= 1 && reply[0] == 0x01;
}

// Wait ms while draining events. Returns false on link down / cancel.
static bool wait_link(uint32_t ms)
{
    uint32_t deadline = now_ms() + ms;
    while ((int32_t)(deadline - now_ms()) > 0) {
        drain_events();
        if (s_link_down || s_disconnect_req) return false;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    drain_events();
    return !s_link_down && !s_disconnect_req;
}

// Disconnect the transport and wait until it reports inactive.
static void cleanup_link(void)
{
    ble_cera_disconnect();
    uint32_t deadline = now_ms() + 1500;
    while (ble_cera_active() && (int32_t)(deadline - now_ms()) > 0) {
        drain_events();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    // Collect a late DISCONNECTED/CONNECT_FAILED from the torn-down
    // attempt so it cannot be mistaken for the next attempt's failure
    // (transport events carry no generation number).
    for (int i = 0; i < 5; i++) {
        vTaskDelay(pdMS_TO_TICKS(40));
        drain_events();
    }
}

static void update_settings_snapshot(const cera_settings_t *st)
{
    lock();
    s_snap.settings_valid = true;
    s_snap.flow = st->flow;
    s_snap.presoak_s = st->presoak_s;
    s_snap.standstill_s = st->standstill_s;
    s_snap.ext_raw = st->extraction_raw;
    s_snap.ext_seconds =
        (int16_t)(cera_extraction_raw_to_seconds(st->extraction_raw) + 0.5f);
    unlock();
}

// Clock payload from system time; the ESP32-C3 has no RTC and this
// firmware sets no SNTP time, so fall back to the build timestamp
// (better than 1970: cup statistics key off the machine clock, and a
// stored reservation fires on machine time — a wildly wrong clock
// could trigger it at a surprising moment; see reservation warning).
static size_t build_clock_payload(uint8_t *out, size_t cap)
{
    int year, month, day, wday, hour, minute, second;
    time_t now = time(NULL);
    struct tm tmv;
    if (now > 1704067200 /* 2024-01-01 */ && localtime_r(&now, &tmv)) {
        year = tmv.tm_year + 1900;
        month = tmv.tm_mon + 1;
        day = tmv.tm_mday;
        wday = tmv.tm_wday;
        hour = tmv.tm_hour;
        minute = tmv.tm_min;
        second = tmv.tm_sec;
        ESP_LOGI(TAG, "clock from system time %04d-%02d-%02d %02d:%02d:%02d",
                 year, month, day, hour, minute, second);
    } else {
        // __DATE__ "Mmm dd yyyy", __TIME__ "hh:mm:ss" (build time).
        static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
        month = 1;
        for (int i = 0; i < 12; i++) {
            if (strncmp(months + i * 3, __DATE__, 3) == 0) month = i + 1;
        }
        day = atoi(__DATE__ + 4);
        year = atoi(__DATE__ + 7);
        hour = atoi(__TIME__);
        minute = atoi(__TIME__ + 3);
        second = atoi(__TIME__ + 6);
        memset(&tmv, 0, sizeof(tmv));
        tmv.tm_year = year - 1900;
        tmv.tm_mon = month - 1;
        tmv.tm_mday = day;
        tmv.tm_hour = hour;
        tmv.tm_min = minute;
        tmv.tm_sec = second;
        tmv.tm_isdst = -1;
        mktime(&tmv); // fills tm_wday
        wday = tmv.tm_wday;
        ESP_LOGI(TAG, "no RTC/system time; clock from build time "
                      "%04d-%02d-%02d %02d:%02d:%02d",
                 year, month, day, hour, minute, second);
    }
    return cera_clock_payload(year, month, day, wday, hour, minute, second,
                              out, cap);
}

// ------------------------------------------------------------- handshake
// One connection attempt. Returns true when READY. On failure sets
// *err_code/*err_text (static strings) and leaves cleanup to the caller.
static bool attempt_once(bool by_addr, const uint8_t addr[6],
                         uint8_t addr_type, const char *name,
                         int *err_code, const char **err_text,
                         bool *reached_link)
{
    *reached_link = false;
    drain_events(); // stale events from a previous attempt/session
    if (ble_cera_active()) cleanup_link();
    drain_events();
    s_link_down = false;
    s_link_fail_status = 0;
    s_discovered_status = INT32_MIN;
    s_subscribed_status = INT32_MIN;
    s_hb_count_attempt = 0;
    s_hb_this_conn = false;
    s_wait_cmd = -1;
    cera_reassembler_init(&s_reasm);

    // BLE stack may still be starting when the user taps connect.
    uint32_t ready_deadline = now_ms() + CERA_BLE_READY_WAIT_MS;
    while (!ble_cera_ble_ready()) {
        if (s_disconnect_req) { *err_code = CERA_ERR_ABORTED; *err_text = "cancelled"; return false; }
        if ((int32_t)(ready_deadline - now_ms()) <= 0) {
            *err_code = CERA_ERR_NOT_READY;
            *err_text = "BLE stack not ready";
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    bool started = by_addr ? ble_cera_connect_addr(addr, addr_type, name)
                           : ble_cera_scan_start();
    if (!started) {
        *err_code = CERA_ERR_NOT_READY;
        *err_text = by_addr ? "connect start failed" : "scan start failed";
        return false;
    }

    // Wait for the link. Scan gets its own budget; once a candidate is
    // found (CONNECTING) the connect budget starts from there.
    uint32_t deadline = now_ms() + (by_addr ? CERA_CONNECT_TIMEOUT_MS
                                            : CERA_SCAN_TIMEOUT_MS);
    bool connect_budget_set = by_addr;
    for (;;) {
        drain_events();
        if (ble_cera_link_up()) { *reached_link = true; break; }
        if (s_link_down) {
            *err_code = s_link_fail_status;
            *err_text = "connect failed";
            return false;
        }
        if (s_disconnect_req) {
            *err_code = CERA_ERR_ABORTED;
            *err_text = "cancelled";
            return false;
        }
        lock();
        cera_link_state_t ls = s_snap.link_state;
        unlock();
        if (!connect_budget_set && ls == CERA_LINK_CONNECTING) {
            deadline = now_ms() + CERA_CONNECT_TIMEOUT_MS;
            connect_budget_set = true;
        }
        if ((int32_t)(deadline - now_ms()) <= 0) {
            *err_code = by_addr ? CERA_ERR_TIMEOUT : CERA_ERR_NO_DEVICE;
            *err_text = by_addr ? "connect timed out"
                                : "machine not found (scan timeout)";
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    uint32_t t_link = now_ms();
    set_link(CERA_LINK_HANDSHAKE, 0);
    ESP_LOGI(TAG, "link up; settling %d ms before subscribe",
             CERA_SETTLE_MS);
    // Settle: commands/subscribe too early make the machine go silent
    // for the whole connection; a drop here fails the attempt at once.
    if (!wait_link(CERA_SETTLE_MS)) {
        *err_code = s_disconnect_req ? CERA_ERR_ABORTED : CERA_ERR_LINK_DOWN;
        *err_text = s_disconnect_req ? "cancelled"
                                     : "dropped during settle";
        return false;
    }

    // v5.16: discovery only AFTER settle. Before, MTU+discovery ran
    // during settle, so the link was never actually quiet -- the
    // machine went silent on most connections (6-15 attempts).
    if (!ble_cera_discover()) {
        *err_code = CERA_ERR_WRITE;
        *err_text = "discovery start failed";
        return false;
    }
    uint32_t disc_deadline = now_ms() + CERA_DISCOVER_TIMEOUT_MS;
    while (s_discovered_status == INT32_MIN) {
        drain_events();
        if (s_link_down || s_disconnect_req) break;
        if ((int32_t)(disc_deadline - now_ms()) <= 0) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (s_discovered_status != 0) {
        *err_code = s_discovered_status == INT32_MIN ? CERA_ERR_TIMEOUT
                                                     : s_discovered_status;
        *err_text = "GATT discovery failed";
        return false;
    }

    ESP_LOGI(TAG, "timing: link+settle+discover %lu ms", (unsigned long)(now_ms()-t_link));
    if (!ble_cera_subscribe()) {
        *err_code = CERA_ERR_WRITE;
        *err_text = "subscribe start failed";
        return false;
    }
    uint32_t sub_deadline = now_ms() + CERA_SUBSCRIBE_TIMEOUT_MS;
    while (s_subscribed_status == INT32_MIN) {
        drain_events();
        if (s_link_down || s_disconnect_req) break;
        if ((int32_t)(sub_deadline - now_ms()) <= 0) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (s_subscribed_status != 0) {
        *err_code = s_subscribed_status == INT32_MIN ? CERA_ERR_TIMEOUT
                                                     : s_subscribed_status;
        *err_text = "subscribe failed";
        return false;
    }

    if (!wait_link(CERA_PRE_HANDSHAKE_MS)) {
        *err_code = s_disconnect_req ? CERA_ERR_ABORTED : CERA_ERR_LINK_DOWN;
        *err_text = s_disconnect_req ? "cancelled"
                                     : "dropped before handshake";
        return false;
    }

    ESP_LOGI(TAG, "timing: subscribed at +%lu ms", (unsigned long)(now_ms()-t_link));
    uint8_t payload[8];
    uint8_t reply[64];
    size_t reply_len = 0;
    req_result_t r;

    // 04 clock. v5.19: non-fatal. v5.18 log: attempts 1-3 died here
    // (no reply in 3x500ms) and tore the link down, yet attempt 5
    // proved the same link answers 15/17 fine. Clock only sets
    // machine time; if 15/17 answer, the link is alive. Only a
    // dead link / cancel aborts here.
    size_t plen = build_clock_payload(payload, sizeof(payload));
    r = exec_request(CERA_CMD_SET_CLOCK, payload, plen,
                     CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                     reply, &reply_len);
    if (r == REQ_LINK_DOWN || r == REQ_ABORTED) {
        *err_code = r == REQ_ABORTED ? CERA_ERR_ABORTED : CERA_ERR_LINK_DOWN;
        *err_text = r == REQ_ABORTED ? "cancelled"
                                     : "dropped during clock (04)";
        return false;
    }
    if (r != REQ_OK || !ack_ok(reply, reply_len))
        ESP_LOGW(TAG, "clock (04) no ack r=%d; continuing handshake "
                      "(non-fatal, 15/17 will prove the link)", r);

    // 15 limits: reply [0x64?, 0xCC?, target_F]; last byte tracks target.
    r = exec_request(CERA_CMD_LIMITS, NULL, 0, CERA_REPLY_TIMEOUT_MS,
                     CERA_SEND_TRIES, reply, &reply_len);
    if (r != REQ_OK || reply_len < 3) {
        *err_code = r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT;
        *err_text = "handshake: no reply to limits (15)";
        return false;
    }
    int16_t target_c =
        (int16_t)(cera_temp_f_to_c(reply[reply_len - 1]) + 0.5f);
    lock();
    s_snap.target_c = target_c;
    unlock();
    ESP_LOGI(TAG, "limits reply %02x %02x %02x target=%dC", reply[0],
             reply[1], reply[2], target_c);

    // 17 settings.
    r = exec_request(CERA_CMD_GET_SETTINGS, NULL, 0, CERA_REPLY_TIMEOUT_MS,
                     CERA_SEND_TRIES, reply, &reply_len);
    cera_settings_t settings;
    if (r != REQ_OK || !cera_settings_parse(reply, reply_len, &settings)) {
        *err_code = r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT;
        *err_text = "handshake: no reply to settings (17)";
        return false;
    }
    update_settings_snapshot(&settings);
    ESP_LOGI(TAG, "settings flow=%u presoak=%us standstill=%us ext_raw=%u",
             settings.flow, settings.presoak_s, settings.standstill_s,
             settings.extraction_raw);

    // 08 device info (fragmented; reassembler handles it).
    // v5.15: 08 is non-critical; one short try, never blocks READY.
    r = exec_request(CERA_CMD_INFO, NULL, 0, 300, 1, reply, &reply_len);
    cera_device_info_t info;
    if (r != REQ_OK || !cera_device_info_parse(reply, reply_len, &info)) {
        ESP_LOGW(TAG, "device info (08) skipped r=%d; continuing", r);
        goto reservation_read;
    }
    lock();
    strncpy(s_snap.device_model, info.model,
            sizeof(s_snap.device_model) - 1);
    s_snap.device_model[sizeof(s_snap.device_model) - 1] = '\0';
    strncpy(s_snap.device_version_a, info.version_a,
            sizeof(s_snap.device_version_a) - 1);
    s_snap.device_version_a[sizeof(s_snap.device_version_a) - 1] = '\0';
    strncpy(s_snap.device_version_b, info.version_b,
            sizeof(s_snap.device_version_b) - 1);
    s_snap.device_version_b[sizeof(s_snap.device_version_b) - 1] = '\0';
    unlock();
    ESP_LOGI(TAG, "device model=%s versions=%s/%s", info.model,
             info.version_a, info.version_b);

  reservation_read:
    // 24 reservation: read-only record. Cmd 0x23 (arm auto-start) is
    // never sent by this firmware. Failure here is non-fatal.
    r = exec_request(CERA_CMD_GET_RESERVATION, NULL, 0, 300, 1,
                     reply, &reply_len); // v5.15 non-critical
    if (r == REQ_OK && reply_len == 6) {
        lock();
        s_snap.reservation_valid = true;
        memcpy(s_snap.reservation_raw, reply, 6);
        s_snap.reservation_hour = reply[1];
        s_snap.reservation_minute = reply[2];
        s_snap.reservation_on = reply[5] != 0;
        unlock();
        if (reply[5])
            ESP_LOGW(TAG, "stored reservation is ON: machine will start "
                          "by itself at %02u:%02u machine time (mode=%u); "
                          "not modified by this firmware",
                     reply[1], reply[2], reply[0]);
        else
            ESP_LOGI(TAG, "stored reservation off (%02u:%02u)",
                     reply[1], reply[2]);
    } else {
        ESP_LOGW(TAG, "reservation read (24) failed r=%d len=%u; continuing",
                 r, (unsigned)reply_len);
    }

    // 00 status: starts the ~1 Hz heartbeat; READY only on first beat.
    r = exec_request(CERA_CMD_STATUS, NULL, 0, CERA_HEARTBEAT_WAIT_MS,
                     CERA_HEARTBEAT_TRIES, reply, &reply_len);
    if (r != REQ_OK || s_hb_count_attempt == 0) {
        *err_code = CERA_ERR_TIMEOUT;
        *err_text = "handshake: no heartbeat after status (00)";
        return false;
    }
    ESP_LOGI(TAG, "timing: handshake total %lu ms (link to READY)",
             (unsigned long)(now_ms() - t_link));
    return true;
}

// Full session: up to 4 attempts, 2/4/8 s between them (v5.16). A scan session
// retries by address once the machine has been found.
static void run_session(const connect_req_t *req)
{
    ble_cera_set_session_active(true); // pause DOT auto-connect meanwhile
    lock();
    s_snap.connected = false;
    s_snap.water_temp_c = -1;
    s_snap.machine_state_raw = -1;
    s_snap.machine_state = CERA_STATE_UNKNOWN;
    s_snap.battery_raw = -1;
    s_snap.running = false;
    s_snap.running_mode = -1;
    // disconnected_while_running deliberately kept until READY: the
    // warning should stay up while we try to regain control.
    unlock();
    clear_error();

    // Mutual exclusion: probe/diag share the second link and the scan.
    if (ble_diag_active()) ble_diag_stop();
    probe_status_t pst = ble_probe_status();
    if (pst == PROBE_CONNECTING || pst == PROBE_DISCOVERING ||
        pst == PROBE_LIVE) {
        ESP_LOGI(TAG, "stopping read-only probe before CERA connect");
        ble_probe_stop();
        // Give the machine a moment to drop the probe link; it accepts
        // a single connection.
        uint32_t deadline = now_ms() + 600;
        while ((int32_t)(deadline - now_ms()) > 0 && !s_disconnect_req)
            vTaskDelay(pdMS_TO_TICKS(50));
    }

    bool by_addr = req->by_addr;
    uint8_t addr[6];
    uint8_t addr_type = req->addr_type;
    char name[24];
    memcpy(addr, req->addr, 6);
    strncpy(name, req->name, sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';

    for (int attempt = 1; attempt <= CERA_MAX_ATTEMPTS; attempt++) {
        if (s_disconnect_req) break;
        set_link(by_addr ? CERA_LINK_CONNECTING : CERA_LINK_SCANNING,
                 (uint8_t)attempt);
        ESP_LOGI(TAG, "connect attempt %d/%d (%s)", attempt,
                 CERA_MAX_ATTEMPTS, by_addr ? "by address" : "scan");
        int err_code = 0;
        const char *err_text = "";
        bool reached_link = false;
        uint8_t peer_before[6];
        ble_cera_peer_info(peer_before, NULL, NULL, 0);
        if (attempt_once(by_addr, addr, addr_type, name,
                         &err_code, &err_text, &reached_link)) {
            lock();
            s_snap.connected = true;
            s_snap.link_state = CERA_LINK_READY;
            s_snap.attempt = (uint8_t)attempt;
            s_snap.disconnected_while_running = false;
            int16_t temp = s_snap.water_temp_c;
            int16_t raw = s_snap.machine_state_raw;
            unlock();
            clear_error();
            ble_cera_set_session_active(false); // DOT scanning resumes
            ESP_LOGI(TAG, "READY on attempt %d: temp=%dC state_raw=%d",
                     attempt, temp, raw);
            return;
        }
        if (s_disconnect_req) {
            cleanup_link();
            break;
        }
        set_error(err_code, err_text);
        ESP_LOGW(TAG, "attempt %d/%d failed: %s (err=%d)", attempt,
                 CERA_MAX_ATTEMPTS, err_text, err_code);
        cleanup_link();
        // Learn the address from a scan find so retries connect directly.
        // Only when this attempt actually saw the machine (link up, or
        // the transport peer changed): peer info survives across
        // sessions and must not turn a fresh scan into a stale-address
        // connect when the machine is simply off.
        if (!by_addr) {
            uint8_t found_addr[6], found_type;
            char found_name[24];
            ble_cera_peer_info(found_addr, &found_type, found_name,
                               sizeof(found_name));
            bool nonzero = false;
            for (int i = 0; i < 6; i++) nonzero |= found_addr[i] != 0;
            bool peer_changed = memcmp(peer_before, found_addr, 6) != 0;
            if (nonzero && found_name[0] &&
                (reached_link || peer_changed)) {
                memcpy(addr, found_addr, 6);
                addr_type = found_type;
                strncpy(name, found_name, sizeof(name) - 1);
                by_addr = true;
            }
        }
        if (attempt < CERA_MAX_ATTEMPTS) {
            uint32_t wait_ms = 2000u << (attempt - 1); // 2/4/8 s; bad runs need spacing
            set_link(CERA_LINK_RETRY_WAIT, (uint8_t)(attempt + 1));
            ESP_LOGI(TAG, "retry %d/%d in %lu ms", attempt + 1,
                     CERA_MAX_ATTEMPTS, (unsigned long)wait_ms);
            uint32_t deadline = now_ms() + wait_ms;
            while ((int32_t)(deadline - now_ms()) > 0 &&
                   !s_disconnect_req) {
                drain_events();
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
    }

    ble_cera_set_session_active(false);
    if (s_stop_pending) {
        s_stop_pending = false;
        ESP_LOGW(TAG, "queued stop dropped: no CERA link");
    }
    lock();
    s_snap.connected = false;
    s_snap.link_up = false;
    s_snap.link_state = s_disconnect_req ? CERA_LINK_IDLE
                                         : CERA_LINK_DISCONNECTED;
    if (s_disconnect_req) s_snap.attempt = 0;
    unlock();
    ESP_LOGI(TAG, "session ended: %s",
             s_disconnect_req ? "cancelled" : "attempts exhausted");
}

// -------------------------------------------------------------- commands
static void finish_cmd(uint8_t cmd, bool ok, int err, const char *text)
{
    lock();
    s_snap.last_cmd = cmd;
    s_snap.last_cmd_ok = ok;
    unlock();
    if (ok) clear_error();
    else set_error(err, text);
    ESP_LOGI(TAG, "cmd=0x%02x %s%s%s", cmd, ok ? "ok" : "FAILED",
             ok ? "" : ": ", ok ? "" : text);
}

static void exec_set_temp(int temp_c)
{
    int clamped = temp_c < CERA_TEMP_MIN_C ? CERA_TEMP_MIN_C
                  : temp_c > CERA_TEMP_MAX_C ? CERA_TEMP_MAX_C : temp_c;
    if (clamped != temp_c)
        ESP_LOGW(TAG, "target %dC clamped to %dC", temp_c, clamped);
    uint8_t payload[1];
    size_t plen = cera_target_payload(clamped, payload, sizeof(payload));
    uint8_t reply[64];
    size_t reply_len = 0;
    req_result_t r = exec_request(CERA_CMD_TARGET_TEMP, payload, plen,
                                  CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                                  reply, &reply_len);
    bool ok = r == REQ_OK && reply_len >= 1 &&
              reply[0] == (uint8_t)cera_temp_c_to_f(clamped);
    if (ok) {
        lock();
        s_snap.target_c = (int16_t)clamped;
        unlock();
    }
    finish_cmd(CERA_CMD_TARGET_TEMP, ok,
               r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT,
               "set target temperature");
}

static void exec_apply_settings(const cmd_item_t *item)
{
    uint8_t reply[64];
    size_t reply_len = 0;
    // 1) Read current settings (unknown bytes must round-trip).
    req_result_t r = exec_request(CERA_CMD_GET_SETTINGS, NULL, 0,
                                  CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                                  reply, &reply_len);
    cera_settings_t cur;
    if (r != REQ_OK || !cera_settings_parse(reply, reply_len, &cur)) {
        finish_cmd(CERA_CMD_SET_SETTINGS, false,
                   r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT,
                   "apply settings: read (17) failed");
        return;
    }
    update_settings_snapshot(&cur);

    // 2) Vendor app re-sends the target temperature before every 18.
    lock();
    int16_t target_c = s_snap.target_c;
    unlock();
    if (target_c > 0) {
        uint8_t payload[1];
        size_t plen = cera_target_payload(target_c, payload,
                                          sizeof(payload));
        r = exec_request(CERA_CMD_TARGET_TEMP, payload, plen,
                         CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                         reply, &reply_len);
        if (r != REQ_OK ||
            !(reply_len >= 1 &&
              reply[0] == (uint8_t)cera_temp_c_to_f(target_c))) {
            finish_cmd(CERA_CMD_SET_SETTINGS, false,
                       r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT,
                       "apply settings: resend target (16) failed");
            return;
        }
    } else {
        ESP_LOGW(TAG, "apply settings: target unknown, skipping 16 resend");
    }

    // 3) Write modified settings.
    cera_settings_t next = cur;
    if (item->apply_mask & APPLY_FLOW)
        next.flow = cera_flow_clamp(item->a);
    if (item->apply_mask & APPLY_PRESOAK)
        next.presoak_s = (uint8_t)(item->b < 0 ? 0
                                   : item->b > 255 ? 255 : item->b);
    if (item->apply_mask & APPLY_STANDSTILL)
        next.standstill_s = (uint8_t)(item->c < 0 ? 0
                                      : item->c > 255 ? 255 : item->c);
    if (item->apply_mask & APPLY_EXT)
        next.extraction_raw = cera_extraction_seconds_to_raw(item->d);
    uint8_t payload[4];
    size_t plen = cera_settings_write_payload(&next, payload,
                                              sizeof(payload));
    r = exec_request(CERA_CMD_SET_SETTINGS, payload, plen,
                     CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                     reply, &reply_len);
    bool ok = r == REQ_OK && ack_ok(reply, reply_len);
    if (!ok) {
        finish_cmd(CERA_CMD_SET_SETTINGS, false,
                   r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT,
                   "apply settings: write (18) failed");
        return;
    }
    ESP_LOGI(TAG, "settings applied flow=%u presoak=%us standstill=%us "
                  "ext_raw=%u", next.flow, next.presoak_s,
             next.standstill_s, next.extraction_raw);
    // 4) Verify by reading back (non-fatal: the write was acknowledged).
    r = exec_request(CERA_CMD_GET_SETTINGS, NULL, 0,
                     CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                     reply, &reply_len);
    cera_settings_t verify;
    if (r == REQ_OK && cera_settings_parse(reply, reply_len, &verify))
        update_settings_snapshot(&verify);
    else
        ESP_LOGW(TAG, "settings verify read (17) failed; write was acked");
    finish_cmd(CERA_CMD_SET_SETTINGS, true, 0, "");
}

// Heartbeat state byte expected while `mode` runs (PROTOCOL.md).
static int16_t heartbeat_state_for_mode(cera_brew_mode_t mode)
{
    switch (mode) {
    case CERA_BREW_HEAT_ONLY: return CERA_HEARTBEAT_HEAT_ONLY;
    case CERA_BREW_HEAT_AND_EXTRACT: return CERA_HEARTBEAT_HEAT_AND_EXTRACT;
    case CERA_BREW_EXTRACT_ONLY: return CERA_HEARTBEAT_EXTRACT_ONLY;
    }
    return -1;
}

static const char *brew_mode_name(cera_brew_mode_t mode)
{
    switch (mode) {
    case CERA_BREW_HEAT_ONLY: return "heat-only";
    case CERA_BREW_HEAT_AND_EXTRACT: return "heat+extract";
    case CERA_BREW_EXTRACT_ONLY: return "extract-only";
    }
    return "?";
}

// Wait (draining events) until the heartbeat reports `want_state`.
// Returns false on timeout / link down / user stop / cancel.
static bool wait_heartbeat_state(int16_t want_state, uint32_t timeout_ms)
{
    uint32_t deadline = now_ms() + timeout_ms;
    for (;;) {
        drain_events();
        lock();
        int16_t raw = s_snap.machine_state_raw;
        unlock();
        if (raw == want_state) return true;
        if (s_link_down || s_disconnect_req || s_stop_pending)
            return false;
        if ((int32_t)(deadline - now_ms()) <= 0) return false;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void exec_start_mode(cera_brew_mode_t mode)
{
    // v5.12 SAFETY: a start executes only if no stop arrived after it
    // was queued (epoch check in control_task) and no stop is pending
    // now. The start frame is sent exactly ONCE and confirmed by
    // heartbeat — never re-sent on a slow ack, so no delayed duplicate
    // start can fire after the user stopped the machine.
    if (s_stop_pending) {
        ESP_LOGW(TAG, "start mode=%d aborted: stop pending", (int)mode);
        finish_cmd(CERA_CMD_BREW, false, CERA_ERR_TIMEOUT,
                   "start aborted by stop");
        return;
    }
    lock();
    int8_t cur_mode = s_snap.running_mode;
    int16_t cur_state = s_snap.machine_state_raw;
    unlock();
    ESP_LOGI(TAG, "start mode=%d (%s) cur_mode=%d hb_state=%d epoch=%lu",
             (int)mode, brew_mode_name(mode), (int)cur_mode,
             (int)cur_state, (unsigned long)s_cmd_epoch);
    if (cur_mode >= 0 && cur_mode <= 2 && cur_mode != (int8_t)mode) {
        uint8_t sp[2];
        size_t splen = cera_brew_payload((cera_brew_mode_t)cur_mode,
                                         false, sp, sizeof(sp));
        uint8_t sreply[64];
        size_t sreply_len = 0;
        ESP_LOGI(TAG, "mode switch: stopping mode=%d first",
                 (int)cur_mode);
        (void)exec_request(CERA_CMD_BREW, sp, splen,
                           CERA_REPLY_TIMEOUT_MS, CERA_SEND_TRIES,
                           sreply, &sreply_len);
        if (s_stop_pending) {
            ESP_LOGW(TAG, "start mode=%d aborted after mode-switch stop: "
                          "user stop pending", (int)mode);
            finish_cmd(CERA_CMD_BREW, false, CERA_ERR_TIMEOUT,
                       "start aborted by stop");
            return;
        }
        if (!wait_heartbeat_state(CERA_HEARTBEAT_IDLE, 2500))
            ESP_LOGW(TAG, "mode switch: no idle heartbeat, "
                          "starting anyway");
        if (s_stop_pending) {
            ESP_LOGW(TAG, "start mode=%d aborted: stop pending",
                     (int)mode);
            finish_cmd(CERA_CMD_BREW, false, CERA_ERR_TIMEOUT,
                       "start aborted by stop");
            return;
        }
    }
    uint8_t payload[2];
    size_t plen = cera_brew_payload(mode, true, payload, sizeof(payload));
    uint8_t reply[64];
    size_t reply_len = 0;
    req_result_t r = exec_request(CERA_CMD_BREW, payload, plen,
                                  CERA_REPLY_TIMEOUT_MS, 1,
                                  reply, &reply_len);
    bool ok = r == REQ_OK && ack_ok(reply, reply_len);
    if (ok) {
        ESP_LOGI(TAG, "start mode=%d ack ok (sent once)", (int)mode);
    } else if (r != REQ_LINK_DOWN && r != REQ_ABORTED &&
               !s_stop_pending) {
        // Ack missing/rejected: machine may still have started.
        // Believe the heartbeat; do NOT re-send the start frame.
        if (wait_heartbeat_state(heartbeat_state_for_mode(mode), 2500)) {
            ok = true;
            ESP_LOGI(TAG, "start mode=%d confirmed by heartbeat "
                          "(ack r=%d, sent once)", (int)mode, (int)r);
        } else {
            lock();
            int16_t raw = s_snap.machine_state_raw;
            unlock();
            ESP_LOGW(TAG, "start mode=%d no ack, hb_state=%d, "
                          "not re-sending", (int)mode, (int)raw);
        }
    }
    if (ok) {
        lock();
        s_snap.running_mode = (int8_t)mode;
        s_running_since_ms = now_ms();
        unlock();
    }
    finish_cmd(CERA_CMD_BREW, ok,
               r == REQ_OK ? CERA_ERR_REJECTED : CERA_ERR_TIMEOUT,
               "start mode");
}

static void exec_stop(void)
{
    s_stop_pending = false;
    s_executing_stop = true;
    lock();
    int8_t running_mode = s_snap.running_mode;
    int16_t raw = s_snap.machine_state_raw;
    unlock();
    cera_brew_mode_t modes[3];
    int count = 0;
    if (running_mode >= 0 && running_mode <= 2) {
        modes[count++] = (cera_brew_mode_t)running_mode;
    } else {
        cera_brew_mode_t from_state;
        if (raw >= 0 &&
            cera_heartbeat_state_to_brew_mode((uint8_t)raw, &from_state)) {
            modes[count++] = from_state;
        } else {
            // Unknown what is running: stop every mode (each is a
            // no-op on the machine if that mode is not active).
            modes[count++] = CERA_BREW_HEAT_ONLY;
            modes[count++] = CERA_BREW_HEAT_AND_EXTRACT;
            modes[count++] = CERA_BREW_EXTRACT_ONLY;
            ESP_LOGW(TAG, "stop: running mode unknown, stopping all modes");
        }
    }
    bool any_ok = false, all_ok = true;
    for (int i = 0; i < count; i++) {
        uint8_t payload[2];
        size_t plen = cera_brew_payload(modes[i], false, payload,
                                        sizeof(payload));
        uint8_t reply[64];
        size_t reply_len = 0;
        req_result_t r = exec_request(CERA_CMD_BREW, payload, plen,
                                      CERA_REPLY_TIMEOUT_MS,
                                      CERA_SEND_TRIES, reply, &reply_len);
        bool ok = r == REQ_OK && ack_ok(reply, reply_len);
        any_ok |= ok;
        all_ok &= ok;
        ESP_LOGI(TAG, "stop mode=%d %s", modes[i], ok ? "ok" : "FAILED");
        if (r == REQ_LINK_DOWN) break;
    }
    if (any_ok) {
        lock();
        s_snap.running_mode = -1; // heartbeat confirms idle
        unlock();
    }
    s_executing_stop = false;
    finish_cmd(CERA_CMD_BREW, all_ok, CERA_ERR_TIMEOUT, "stop");
}

static void handle_disconnect(void)
{
    // Drop connect requests queued before the disconnect.
    connect_req_t stale;
    while (xQueueReceive(s_req_queue, &stale, 0) == pdTRUE) {}
    bool was_connected, was_running;
    lock();
    was_connected = s_snap.connected;
    was_running = s_snap.running || s_snap.running_mode >= 0;
    unlock();
    if (ble_cera_active()) cleanup_link();
    ble_cera_set_session_active(false);
    s_stop_pending = false;
    lock();
    s_snap.connected = false;
    s_snap.link_up = false;
    if (was_running && was_connected)
        s_snap.disconnected_while_running = true;
    s_snap.link_state = (was_connected || was_running)
                            ? CERA_LINK_DISCONNECTED : CERA_LINK_IDLE;
    if (s_snap.link_state == CERA_LINK_IDLE) s_snap.attempt = 0;
    unlock();
    ESP_LOGI(TAG, "disconnected by request (was_connected=%d running=%d)",
             was_connected, was_running);
}

static void control_task(void *arg)
{
    (void)arg;
    for (;;) {
        drain_events();
        if (s_disconnect_req) {
            s_disconnect_req = false;
            handle_disconnect();
            continue;
        }
        connect_req_t req;
        if (xQueueReceive(s_req_queue, &req, 0) == pdTRUE) {
            run_session(&req); // drains events / watches cancel inside
            continue;
        }
        lock();
        bool connected = s_snap.connected;
        unlock();
        if (connected && s_stop_pending) {
            exec_stop(); // priority over queued commands
            continue;
        }
        cmd_item_t item;
        if (xQueueReceive(s_cmd_queue, &item, 0) == pdTRUE) {
            if (item.epoch != s_cmd_epoch) {
                ESP_LOGW(TAG, "stale queued command dropped after stop: "
                              "type=%d a=%d epoch=%lu current=%lu",
                         (int)item.type, item.a,
                         (unsigned long)item.epoch,
                         (unsigned long)s_cmd_epoch);
                continue;
            }
            if (!connected) {
                ESP_LOGW(TAG, "queued command dropped: not connected");
                continue;
            }
            switch (item.type) {
            case CMD_SET_TEMP: exec_set_temp(item.a); break;
            case CMD_APPLY_SETTINGS: exec_apply_settings(&item); break;
            case CMD_START_MODE:
                exec_start_mode((cera_brew_mode_t)item.a);
                break;
            }
            continue;
        }
        if (!connected && s_stop_pending) {
            // Stop was queued during a session that has since ended;
            // run_session normally clears this, belt and braces.
            lock();
            cera_link_state_t ls = s_snap.link_state;
            unlock();
            if (ls == CERA_LINK_IDLE || ls == CERA_LINK_DISCONNECTED) {
                s_stop_pending = false;
                ESP_LOGW(TAG, "queued stop dropped: no CERA link");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ---------------------------------------------------------------- public
void cera_init(void)
{
    if (s_started) return;
    s_lock = xSemaphoreCreateMutex();
    s_cmd_queue = xQueueCreate(8, sizeof(cmd_item_t));
    s_req_queue = xQueueCreate(2, sizeof(connect_req_t));
    s_evt_queue = xQueueCreate(16, sizeof(evt_item_t));
    if (!s_lock || !s_cmd_queue || !s_req_queue || !s_evt_queue) {
        ESP_LOGE(TAG, "init failed: out of memory");
        return;
    }
    snapshot_defaults(&s_snap);
    // Registration is just a pointer store in ble_scale, so this is safe
    // before ble_scale_start() (main calls cera_init() first).
    ble_cera_set_handler(transport_handler, NULL);
    if (xTaskCreate(control_task, "cera_ctrl", 6144, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "init failed: task create");
        return;
    }
    s_started = true;
    ESP_LOGI(TAG, "control task started");
}

static bool enqueue_connect(bool by_addr, const uint8_t addr[6],
                            uint8_t addr_type, const char *name)
{
    if (!s_started) return false;
    lock();
    cera_link_state_t ls = s_snap.link_state;
    bool busy = ls == CERA_LINK_SCANNING || ls == CERA_LINK_CONNECTING ||
                ls == CERA_LINK_HANDSHAKE || ls == CERA_LINK_RETRY_WAIT ||
                ls == CERA_LINK_READY;
    if (!busy) {
        // Optimistic state so a second tap cannot queue a second session.
        s_snap.link_state = by_addr ? CERA_LINK_CONNECTING
                                    : CERA_LINK_SCANNING;
        s_snap.attempt = 1;
        if (by_addr) {
            memcpy(s_snap.peer_addr, addr, 6);
            s_snap.peer_addr_type = addr_type;
            strncpy(s_snap.peer_name, name ? name : "",
                    sizeof(s_snap.peer_name) - 1);
            s_snap.peer_name[sizeof(s_snap.peer_name) - 1] = '\0';
        }
    }
    unlock();
    if (busy) {
        ESP_LOGW(TAG, "connect request ignored: already %d", ls);
        return false;
    }
    connect_req_t req;
    memset(&req, 0, sizeof(req));
    req.by_addr = by_addr;
    if (by_addr) memcpy(req.addr, addr, 6);
    req.addr_type = addr_type;
    strncpy(req.name, name ? name : "", sizeof(req.name) - 1);
    if (xQueueSend(s_req_queue, &req, 0) != pdTRUE) {
        set_link(CERA_LINK_IDLE, 0);
        lock();
        s_snap.attempt = 0;
        unlock();
        return false;
    }
    return true;
}

bool cera_connect_start(void)
{
    return enqueue_connect(false, NULL, 0, NULL);
}

bool cera_connect_addr(const uint8_t addr[6], uint8_t addr_type,
                       const char *name)
{
    if (!addr) return false;
    return enqueue_connect(true, addr, addr_type, name);
}

void cera_disconnect(void)
{
    if (s_started) {
        s_cmd_epoch++; // void queued commands across the disconnect
        s_disconnect_req = true;
    }
}

void cera_snapshot(cera_snapshot_t *out)
{
    if (!out) return;
    if (!s_started) {
        snapshot_defaults(out);
        return;
    }
    lock();
    *out = s_snap;
    uint32_t now = now_ms();
    out->heartbeat_age_ms = s_have_hb ? now - s_last_hb_ms : UINT32_MAX;
    out->heartbeat_stale = out->connected && s_have_hb &&
                           out->heartbeat_age_ms > 3000;
    out->run_ms = (out->running || out->running_mode >= 0 ||
                   out->disconnected_while_running) && s_running_since_ms
                      ? now - s_running_since_ms : 0;
    unlock();
}

bool cera_connected(void)
{
    if (!s_started) return false;
    lock();
    bool connected = s_snap.connected;
    unlock();
    return connected;
}

int cera_water_temp_c(void)
{
    if (!s_started) return -1;
    lock();
    int temp = s_snap.connected ? s_snap.water_temp_c : -1;
    unlock();
    return temp;
}

cera_state_t cera_state(void)
{
    if (!s_started) return CERA_STATE_UNKNOWN;
    lock();
    cera_state_t state = s_snap.connected ? s_snap.machine_state
                                          : CERA_STATE_UNKNOWN;
    unlock();
    return state;
}

int cera_pressure_bar_tenths(void)
{
    return -1; // not carried by the protocol
}

uint32_t cera_run_ms(void)
{
    cera_snapshot_t snap;
    cera_snapshot(&snap);
    return snap.run_ms;
}

bool cera_telemetry(cera_telemetry_t *out)
{
    if (!out || !s_started || !s_hb_this_conn) return false;
    lock();
    out->t_ms = s_last_hb_ms;
    out->temp_c_tenths = s_snap.water_temp_c >= 0
                             ? (int16_t)(s_snap.water_temp_c * 10) : -1;
    out->pressure_bar_tenths = -1;
    out->state = (uint8_t)s_snap.machine_state;
    unlock();
    return true;
}

static bool enqueue_cmd(const cmd_item_t *item_in)
{
    cmd_item_t tagged = *item_in;
    tagged.epoch = s_cmd_epoch;
    const cmd_item_t *item = &tagged;
    if (!s_started) return false;
    lock();
    bool connected = s_snap.connected;
    unlock();
    if (!connected) {
        ESP_LOGW(TAG, "command refused: CERA not connected");
        return false;
    }
    if (xQueueSend(s_cmd_queue, item, 0) != pdTRUE) {
        ESP_LOGW(TAG, "command refused: queue full");
        return false;
    }
    return true;
}

bool cera_set_temp_c(int temp_c)
{
    cmd_item_t item = { .type = CMD_SET_TEMP, .a = temp_c };
    return enqueue_cmd(&item);
}

bool cera_set_flow_level(int level)
{
    cmd_item_t item = { .type = CMD_APPLY_SETTINGS, .a = level,
                        .apply_mask = APPLY_FLOW };
    return enqueue_cmd(&item);
}

bool cera_apply_settings(int flow, int presoak_s, int standstill_s,
                         int ext_seconds)
{
    cmd_item_t item = { .type = CMD_APPLY_SETTINGS, .a = flow,
                        .b = presoak_s, .c = standstill_s,
                        .d = ext_seconds, .apply_mask = APPLY_ALL };
    return enqueue_cmd(&item);
}

bool cera_start_mode(cera_brew_mode_t mode)
{
    if (mode != CERA_BREW_HEAT_ONLY &&
        mode != CERA_BREW_HEAT_AND_EXTRACT &&
        mode != CERA_BREW_EXTRACT_ONLY)
        return false;
    cmd_item_t item = { .type = CMD_START_MODE, .a = mode };
    return enqueue_cmd(&item);
}

bool cera_start_heating(void) { return cera_start_mode(CERA_BREW_HEAT_ONLY); }
bool cera_start_brew(void)
{
    return cera_start_mode(CERA_BREW_HEAT_AND_EXTRACT);
}
bool cera_dispense_empty_cup(void)
{
    return cera_start_mode(CERA_BREW_EXTRACT_ONLY);
}

bool cera_stop(void)
{
    if (!s_started) return false;
    lock();
    cera_link_state_t ls = s_snap.link_state;
    bool accept = s_snap.connected || ls == CERA_LINK_SCANNING ||
                  ls == CERA_LINK_CONNECTING || ls == CERA_LINK_HANDSHAKE ||
                  ls == CERA_LINK_RETRY_WAIT;
    unlock();
    if (!accept) {
        ESP_LOGW(TAG, "stop refused: no CERA link/session");
        return false;
    }
    // Priority flag, not a queue item: the task checks it before every
    // queued command and aborts a command waiting for its reply, so a
    // stop never waits behind a settings write. Repeated stops coalesce.
    // v5.12: bump the epoch FIRST so every command queued before this
    // stop (params/start still waiting) is dropped, never executed
    // after the stop. Commands queued after (new user press) carry the
    // new epoch and run normally.
    s_cmd_epoch++;
    s_stop_pending = true;
    ESP_LOGI(TAG, "stop requested, epoch now %lu (queued commands "
                  "from before are void)",
             (unsigned long)s_cmd_epoch);
    return true;
}
#endif // ESP_PLATFORM

// NimBLE BLE Central link to a Timemore Black Mirror DOT scale.
#pragma once

#include "esp_err.h"
#include "probe_data.h"
#include "timemore_protocol.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BLE_SCALE_OFF = 0,
    BLE_SCALE_SCANNING,
    BLE_SCALE_CONNECTING,
    BLE_SCALE_CONNECTED,  // link up, service discovery / subscribe in progress
    BLE_SCALE_READY,      // subscribed to weight notifications
    BLE_SCALE_ERROR,
} ble_scale_status_t;

typedef struct {
    ble_scale_status_t status;
    int last_error;
    char peer_name[24];
    int8_t rssi;
    tm_state_t scale;
} ble_scale_snapshot_t;

// Create the internal lock + default snapshot. MUST be called before
// any task/timer that reads snapshots (v4.3 reboot-loop fix).
void ble_scale_early_init(void);

// Start NimBLE and begin scanning. Safe to call once.
esp_err_t ble_scale_start(void);

// Call periodically (e.g. every 200 ms) to restart scanning after disconnects.
void ble_scale_tick(void);

void ble_scale_snapshot(ble_scale_snapshot_t *out);

// Send a protocol frame to the scale. Returns false when not connected.
bool ble_scale_send(const uint8_t *frame, size_t len);

bool ble_scale_ready(void);

// v5.10 last-device memory: main persists the last connected DOT /
// CERA addresses in NVS. The scale scan prefers the remembered DOT
// (other DOT-named advertisers are ignored for the first 8 s of a
// scan, then any DOT is accepted so a replaced scale still works).
void ble_scale_set_last_peer(const uint8_t addr[6], uint8_t addr_type);
// Address/type/name of the DOT most recently connected (or being
// connected). Returns false when none is known yet.
bool ble_scale_peer_info(uint8_t addr_out[6], uint8_t *addr_type_out,
                         char *name_out, size_t name_cap);

// ---- Diagnostic scan (v3, for locating the CERA58 before protocol capture)
// Scan-only: never connects. While active, DOT auto-connect is paused
// (an existing DOT connection stays up and keeps streaming). Results list
// every advertiser seen, with name / RSSI / advertised 16-bit service UUIDs.
#define BLE_DIAG_MAX 16
typedef struct {
    char name[24];
    int8_t rssi;
    uint16_t uuids16[4];
    uint8_t uuid_count;
    bool has_mfg_data;
    uint8_t addr[6];     // BLE address (for probe connect)
    uint8_t addr_type;   // BLE_ADDR_PUBLIC / RANDOM
    bool is_cera;        // candidate: PCM03S/CERA name or FFF0 adv
} ble_diag_dev_t;

void ble_diag_start(void);
void ble_diag_stop(void);
bool ble_diag_active(void);
// Copy up to max devices, returns count. CERA/PCM03S-named devices first.
int ble_diag_list(ble_diag_dev_t *out, int max);

// ---- CERA58 read-only probe (v3.1)
// Connects to the selected machine as a second BLE link (DOT stays
// connected), enumerates the full GATT table, reads readable
// characteristics once and subscribes to every notify/indicate
// characteristic. READ-ONLY: the only write ever sent is the CCCD
// subscription value. Results land in probe_result_t + serial log.
typedef enum {
    PROBE_IDLE = 0,     // never run / exited
    PROBE_CONNECTING,
    PROBE_DISCOVERING,  // services/chrs/dscs/reads/subscribes
    PROBE_LIVE,         // subscribed, recording notifications
    PROBE_DISCONNECTED, // link dropped (result kept)
    PROBE_ERROR,
} probe_status_t;

// Start probing a device from the diagnostic list. Stops diag scan.
// Returns false when BLE is not ready or a probe is already running.
bool ble_probe_start(const ble_diag_dev_t *dev);
// Disconnect the probe link (result is kept for review / NVS save).
void ble_probe_stop(void);
probe_status_t ble_probe_status(void);
// Monotonic counter bumped on every result change (UI redraw / NVS save).
uint32_t ble_probe_revision(void);
// Copy the current/last probe result. Returns false when empty.
bool ble_probe_snapshot(probe_result_t *out);
// Restore a saved result (from NVS at boot) for review pages.
void ble_probe_restore(const probe_result_t *saved);

// ---- CERA58 control transport (v4, used by cera_control.c)
// The machine is a second BLE link alongside the DOT, reusing the probe's
// second-connection mechanism. Probe, diagnostic scan and CERA control
// are mutually exclusive: starting one stops/refuses the others. The
// machine exposes the same FFF0/FFF1/FFF2 UUIDs as the scale, so links
// are distinguished strictly by connection handle: ble_cera_write() can
// only ever write to the CERA connection's FFF2 handle, never the
// scale's, and notifications are routed by the per-connection GAP
// callback plus an attribute-handle check.
//
// This layer is transport only (scan / connect / GATT discovery /
// subscribe / write / notify). Timing policy (settle, handshake,
// retries) and the command queue live in cera_control.c, which drives
// this API from its own task and receives events through the handler.
// The handler runs in the NimBLE host task and must not block (post to
// a queue and return).
typedef enum {
    BLE_CERA_EVT_CONNECTING = 0, // found by scan, GAP connect started
    BLE_CERA_EVT_CONNECTED,      // link up; discovery running, not subscribed
    BLE_CERA_EVT_CONNECT_FAILED, // status = NimBLE connect status
    BLE_CERA_EVT_DISCONNECTED,   // status = disconnect reason
    BLE_CERA_EVT_DISCOVERED,     // FFF1/FFF2/CCCD known; status 0 ok, <0 fail
    BLE_CERA_EVT_SUBSCRIBED,     // CCCD write done; status 0 ok
    BLE_CERA_EVT_NOTIFY,         // FFF1 notification; data/len valid
} ble_cera_evt_t;

// data/len: notification bytes for BLE_CERA_EVT_NOTIFY, peer name
// (NUL-terminated) for CONNECTING/CONNECTED, otherwise NULL/0.
typedef void (*ble_cera_handler_t)(ble_cera_evt_t evt, int status,
                                   const uint8_t *data, uint16_t len,
                                   void *arg);

// Register the event handler. Safe before ble_scale_start().
void ble_cera_set_handler(ble_cera_handler_t handler, void *arg);

// True once NimBLE has synced and scan/connect can be started.
bool ble_cera_ble_ready(void);
// True while a CERA scan/connect/link is active (probe/diag exclusion).
bool ble_cera_active(void);
// True while the CERA BLE link is up (before/after handshake).
bool ble_cera_link_up(void);

// Scan for an advertisement whose name contains PCM03S or CERA and
// connect to the first match. Replaces any DOT/diag scan; stops the
// probe. Returns false when BLE is not ready or CERA is already active.
bool ble_cera_scan_start(void);
// Connect directly to a known address (e.g. from the diagnostic list).
bool ble_cera_connect_addr(const uint8_t addr[6], uint8_t addr_type,
                           const char *name);
// Subscribe to FFF1 notifications (CCCD). Call after BLE_CERA_EVT_CONNECTED
// and DISCOVERED; cera_control delays this by the ~4 s settle the
// machine needs. Returns false when handles are not known yet.
bool ble_cera_discover(void);
// Subscribe to FFF1 notifications (CCCD) after DISCOVERED.
bool ble_cera_subscribe(void);
// Write one frame to the machine's FFF2 (write without response).
// Refuses unless the CERA link is up and subscribed.
bool ble_cera_write(const uint8_t *frame, size_t len);
// Stop scanning / cancel a pending connect / terminate the link.
void ble_cera_disconnect(void);
// Last peer seen by scan or connect_addr. Any out pointer may be NULL;
// name buffer should hold 24 bytes.
void ble_cera_peer_info(uint8_t addr_out[6], uint8_t *addr_type_out,
                        char *name_out, size_t name_cap);
// While a CERA session is being established (scan/connect/handshake/
// retry), DOT auto-connect scanning is paused so a second pending
// connect cannot disturb the machine's fragile fresh link. An existing
// DOT connection is unaffected. cera_control clears this once READY
// (links then coexist) or when the session ends.
void ble_cera_set_session_active(bool active);

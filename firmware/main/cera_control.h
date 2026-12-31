// CERA58 (PCM03S-MAX) coffee-machine control layer — real BLE control (v4).
//
// Protocol: PCM03-family BLE protocol reverse-engineered by the CeraLib
// project (see ../ceralib/PROTOCOL.md); frame codec / payload logic lives
// in cera_protocol.h/.c (pure logic). This layer owns the connection
// state machine, the command queue and the UI-facing snapshot; the actual
// NimBLE second link (scan / connect / discovery / subscribe / write /
// notify routing, kept strictly separate from the DOT scale link by
// connection handle) lives in ble_scale.c behind the ble_cera_* transport
// API in ble_scale.h.
//
// Connection behaviour mirrors CeraLib's client.py, which encodes the
// machine's quirks measured on real hardware: ~4 s settle after connect
// (a drop during settle fails the attempt at once), subscribe FFF1, ~1 s
// pause, then handshake 04 clock -> 15 limits -> 17 settings -> 08 info
// -> (24 reservation read, record-only) -> 00 status; READY only after
// the first heartbeat. Commands wait for a reply with the same cmd byte,
// re-sent after ~0.5 s, up to 3 sends. A bad connection (settle drop or
// silent handshake) is torn down and retried on a fresh connection, up to
// 4 attempts with 2/4/6 s gaps. All of this runs in a dedicated task;
// nothing here blocks the UI or the scale.
//
// Safety:
// - Target temperature is clamped to 38..95 C (CERA_TEMP_MIN_C/MAX_C).
// - The reservation auto-start command 0x23 is NEVER sent. Cmd 0x24 is
//   read once during the handshake and only recorded in the snapshot
//   (reservation_*), so the UI can warn that the machine may start by
//   itself at the stored time. Nothing here arms or cancels it.
// - If the link drops while the machine is running,
//   disconnected_while_running is set in the snapshot: the machine may
//   keep heating/extracting with nobody able to stop it over BLE, and
//   the UI should say so prominently. This layer never reconnects on
//   its own; since v5.10 the UI layer auto-connects on entering the
//   CERA+ home page and auto-reconnects there after a drop (manual
//   disconnect suppresses it), by calling cera_connect_start() again.
//
// Command functions are thread-safe: they validate + enqueue, and the
// control task executes them in order (cera_stop jumps the queue and
// aborts a command still waiting for its reply). They return true when
// the command was accepted into the queue, NOT when the machine has
// acknowledged it; the outcome lands in the snapshot (last_cmd /
// last_cmd_ok / last_error) and the serial log. They return false when
// not connected (READY), when the queue is full, or on invalid input.
//
// This header is pure C (no ESP-IDF dependency) so host tests can include
// it; cera_control.c provides a no-op stub off-device (!ESP_PLATFORM).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "cera_protocol.h" // cera_brew_mode_t, CERA_TEMP_*, CERA_FLOW_*

#ifdef __cplusplus
extern "C" {
#endif

// Machine state mapped from the heartbeat state byte (raw values:
// 0 idle, 5 heat, 1 heat+extract, 3 extract; see cera_heartbeat_state_t
// in cera_protocol.h and machine_state_raw in the snapshot).
typedef enum {
    CERA_STATE_UNKNOWN = 0,
    CERA_STATE_IDLE,
    CERA_STATE_HEATING,    // raw 5, mode CERA_BREW_HEAT_ONLY
    CERA_STATE_BREWING,    // raw 1, mode CERA_BREW_HEAT_AND_EXTRACT
    CERA_STATE_DISPENSING, // raw 3, mode CERA_BREW_EXTRACT_ONLY （空杯出水）
    CERA_STATE_DONE,       // never reported by the machine; kept for UI flow
    CERA_STATE_ERROR,      // never reported by the machine; kept for UI flow
} cera_state_t;

// Link state for the UI. RETRY_WAIT means a connection attempt failed and
// the next one (snapshot.attempt) starts after a 2/4/6 s pause.
typedef enum {
    CERA_LINK_IDLE = 0,  // 未连接 (never connected / cancelled / closed idle)
    CERA_LINK_SCANNING,  // 扫描中 (looking for PCM03S/CERA advertisement)
    CERA_LINK_CONNECTING,// 连接中 (GAP connect in progress)
    CERA_LINK_HANDSHAKE, // 握手中 (settle + subscribe + 04/15/17/08/00)
    CERA_LINK_RETRY_WAIT,// 重试等待 (attempt = upcoming attempt number)
    CERA_LINK_READY,     // 已连接 (handshake done, heartbeat flowing)
    CERA_LINK_DISCONNECTED, // 已断开 (was connected / attempts exhausted)
} cera_link_state_t;

// One telemetry sample for curve recording. The protocol carries no
// pressure reading, so pressure_bar_tenths stays -1.
typedef struct {
    uint32_t t_ms;
    int16_t temp_c_tenths;      // measured water temp, 0.1 C; -1 unknown
    int16_t pressure_bar_tenths; // 0.1 bar; -1 unknown (not in protocol)
    uint8_t state;              // cera_state_t
} cera_telemetry_t;

// UI-facing snapshot; copy out with cera_snapshot(). Fields that are
// unknown carry -1 / false / empty string as noted. Values from the last
// session are kept after a disconnect (connected=false marks them stale),
// except water_temp_c/machine_state which cera_water_temp_c()/cera_state()
// report as unknown while disconnected.
typedef struct {
    bool connected;            // handshake done (link_state == READY)
    bool link_up;              // BLE link up, handshake may still run
    cera_link_state_t link_state;
    uint8_t attempt;           // current/upcoming attempt 1..4, 0 when idle
    char peer_name[24];        // advertisement name, "" when unknown
    uint8_t peer_addr[6];      // BLE address (little-endian, as advertised)
    uint8_t peer_addr_type;    // 0 public / 1 random

    int16_t water_temp_c;      // heartbeat water temp, -1 unknown
    cera_state_t machine_state;
    int16_t machine_state_raw; // heartbeat state byte 0/5/1/3, -1 unknown
    int16_t battery_raw;       // heartbeat battery byte (scale unconfirmed), -1 unknown
    bool running;              // last heartbeat said heat/extract running
    int8_t running_mode;       // cera_brew_mode_t while running, else -1
    uint32_t run_ms;           // ms since the current run was first seen
    bool disconnected_while_running; // link lost mid-run: machine may still run

    int16_t target_c;          // target water temp C, -1 unknown
    bool settings_valid;
    uint8_t flow;              // flow slider step 1..15
    uint8_t presoak_s;
    uint8_t standstill_s;
    uint8_t ext_raw;           // raw extraction-time byte from cmd 0x17
    int16_t ext_seconds;       // inferred seconds (raw/2 + 60), -1 unknown

    char device_model[32];     // cmd 0x08, e.g. "PCM03SMAX"
    char device_version_a[32]; // cmd 0x08 version strings (hw/fw unresolved)
    char device_version_b[32];

    // Stored reservation (cmd 0x24, read-only record; never written here).
    bool reservation_valid;
    bool reservation_on;       // machine will start by itself at hour:minute
    uint8_t reservation_hour;
    uint8_t reservation_minute;
    uint8_t reservation_raw[6];

    int last_error;            // 0 none; negative internal / NimBLE status
    char last_error_text[40];
    int16_t last_cmd;          // last executed command byte, -1 none
    bool last_cmd_ok;          // machine acknowledged it as expected
    uint32_t bad_frame_count;  // dropped frames (checksum/fragment errors)
    uint32_t heartbeat_age_ms; // ms since last heartbeat, UINT32_MAX if none
    bool heartbeat_stale;      // connected but no heartbeat for > 3 s
} cera_snapshot_t;

// Create the control task + queues and register with the BLE transport.
// Idempotent. Call once at boot (before or after ble_scale_start()).
void cera_init(void);

// Start a connection session: scan for the machine advertisement
// (Hi-t-<id>_<addr4>, legacy PCM03S/CERA names also match), connect,
// handshake, retry bad connections
// (up to 4 attempts). Stops the diagnostic scan / read-only probe first
// (they share the second BLE link). Returns true when the request was
// accepted (not already connected/connecting). While a session is being
// established, DOT auto-connect is paused; an existing DOT link is
// unaffected, and DOT scanning resumes once the CERA link is READY.
bool cera_connect_start(void);

// Same, but connect directly to a device picked from the diagnostic
// list (ble_diag_dev_t addr/addr_type/name). Retries reuse the address.
// name may be NULL.
bool cera_connect_addr(const uint8_t addr[6], uint8_t addr_type,
                       const char *name);

// Cancel a session in progress or close the link. If the machine is
// running it keeps running (disconnected_while_running is set); this
// never sends a stop first — call cera_stop() for that.
void cera_disconnect(void);

// Copy the current snapshot. Safe from any task.
void cera_snapshot(cera_snapshot_t *out);

// True once the handshake finished and heartbeats are flowing.
bool cera_connected(void);

// Current water temperature in whole degrees C, or -1 when unknown /
// not connected.
int cera_water_temp_c(void);

// Machine state / pressure / run timer. Pressure is not carried by the
// protocol and always returns -1; run_ms is 0 when not running.
cera_state_t cera_state(void);
int cera_pressure_bar_tenths(void);
uint32_t cera_run_ms(void);

// Latest telemetry sample for curve recording; false when no heartbeat
// has been received on the current connection.
bool cera_telemetry(cera_telemetry_t *out);

// Commands (see header note: true = queued, not acknowledged).
// Set target water temperature; clamped to 38..95 C (cmd 0x16).
bool cera_set_temp_c(int temp_c);
// Set only the flow slider step 1..15, keeping the machine's other
// settings (read-modify-write 0x17 -> resend 0x16 target -> 0x18).
bool cera_set_flow_level(int level);
// Apply settings the vendor-app way: read 0x17, resend the current
// target temperature (0x16, when known), then write 0x18.
// flow is clamped to 1..15, presoak/standstill to 0..255 s,
// ext_seconds to the inferred-formula range 60..187 s.
bool cera_apply_settings(int flow, int presoak_s, int standstill_s,
                         int ext_seconds);
// Start a brew mode (cmd 0x02, on=1): heat only / heat+extract /
// extract only.
bool cera_start_mode(cera_brew_mode_t mode);
bool cera_start_heating(void);       // CERA_BREW_HEAT_ONLY （加热）
bool cera_start_brew(void);          // CERA_BREW_HEAT_AND_EXTRACT
bool cera_dispense_empty_cup(void);  // CERA_BREW_EXTRACT_ONLY （空杯出水）
// Stop whatever is running (cmd 0x02, on=0 for the running mode; when
// the running mode is unknown, all three modes are stopped in turn).
// Priority: jumps the command queue and aborts a command still waiting
// for its reply. Also accepted while the handshake is still running
// (executes immediately once READY) so a machine found running can be
// stopped as soon as the link allows.
bool cera_stop(void);

#ifdef __cplusplus
}
#endif

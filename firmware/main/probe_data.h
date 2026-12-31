// CERA58 read-only BLE probe: pure data model + formatting (host-testable).
//
// The probe connects to the coffee machine, enumerates its GATT table,
// subscribes to notifications (CCCD write is the ONLY write ever made),
// reads readable characteristics once, and records everything so the
// protocol can be reverse-engineered from photos / serial logs.
// No ESP-IDF dependency here; ble_scale.c fills this structure.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROBE_MAX_SVC   12
#define PROBE_MAX_CHR   40
#define PROBE_MAX_DSC   48
#define PROBE_MAX_LINES 110
#define PROBE_LINE_LEN  56
#define PROBE_MAX_NOTIF 64
#define PROBE_NOTIF_DATA 24
#define PROBE_READ_DATA 24

typedef struct {
    char uuid[40];       // "FFF0" or full 128-bit string
    uint16_t start_handle;
    uint16_t end_handle;
} probe_svc_t;

typedef struct {
    char uuid[40];
    uint16_t def_handle;
    uint16_t val_handle;
    uint8_t properties;  // BLE GATT chr properties bitmask
    uint16_t cccd_handle; // 0 = none found
    bool subscribed;
    int8_t read_status;  // 0 = not tried, 1 = ok, -1 = failed
    uint8_t read_len;
    uint8_t read_val[PROBE_READ_DATA];
} probe_chr_t;

typedef struct {
    char uuid[40];
    uint16_t handle;
    uint16_t chr_val_handle; // owning characteristic value handle
} probe_dsc_t;

typedef struct {
    uint32_t t_ms;          // ms since probe connect
    uint16_t handle;        // characteristic value handle
    char uuid[12];          // short uuid label for display
    uint8_t len;            // full notification length
    uint8_t data[PROBE_NOTIF_DATA]; // first bytes (len may exceed)
} probe_notif_t;

// Whole probe session. Sized for NVS blob storage (~9 KB).
typedef struct {
    char dev_name[24];
    char addr[18];          // "AA:BB:CC:DD:EE:FF"
    uint8_t svc_count;
    uint8_t chr_count;
    uint8_t dsc_count;
    bool discovery_done;
    bool truncated;         // table larger than our caps
    probe_svc_t svc[PROBE_MAX_SVC];
    probe_chr_t chr[PROBE_MAX_CHR];
    probe_dsc_t dsc[PROBE_MAX_DSC];
    uint32_t notif_total;   // all notifications seen this session
    uint8_t notif_count;    // entries valid in ring (<= PROBE_MAX_NOTIF)
    uint8_t notif_head;     // next ring write index
    probe_notif_t notif[PROBE_MAX_NOTIF];
} probe_result_t;

void probe_result_init(probe_result_t *r, const char *name, const char *addr);

// Append helpers; return false when the cap is hit (sets truncated).
bool probe_add_svc(probe_result_t *r, const char *uuid,
                   uint16_t start_handle, uint16_t end_handle);
bool probe_add_chr(probe_result_t *r, const char *uuid, uint16_t def_handle,
                   uint16_t val_handle, uint8_t properties);
bool probe_add_dsc(probe_result_t *r, const char *uuid, uint16_t handle,
                   uint16_t chr_val_handle);

// Find characteristic index by value handle, or -1.
int probe_chr_by_handle(const probe_result_t *r, uint16_t val_handle);

// Record one notification into the ring (oldest overwritten).
void probe_add_notif(probe_result_t *r, uint32_t t_ms, uint16_t handle,
                     const char *uuid, const uint8_t *data, uint16_t len);

// Ring access in chronological order: idx 0 = oldest kept.
const probe_notif_t *probe_notif_at(const probe_result_t *r, int idx);

// "01 02 AB" style hex, truncated with ".." when it does not fit.
void probe_hex(char *out, size_t cap, const uint8_t *data, size_t len);
// Printable ASCII with '.' for non-printable.
void probe_ascii(char *out, size_t cap, const uint8_t *data, size_t len);
// Properties bitmask -> "R W N I" style short string ("-" when none).
void probe_props(char *out, size_t cap, uint8_t properties);
// Short display label for a uuid string: 16-bit as-is, 128-bit first 8 hex.
void probe_uuid_short(char *out, size_t cap, const char *uuid);

// Render the GATT table + read values as display lines.
// Returns line count written (<= max_lines).
int probe_format_table(const probe_result_t *r, char lines[][PROBE_LINE_LEN],
                       int max_lines);
// Render one notification as a display line: "12.3s FFF1 4B 01 02.."
void probe_format_notif(const probe_notif_t *n, char *out, size_t cap);

#ifdef __cplusplus
}
#endif

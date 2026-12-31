// CERA58 / PCM03-family (PCM03SMAX) BLE protocol: pure logic layer.
//
// Protocol facts (frame layout, command payloads, field positions) and the
// captured test vectors used by tests/test_cera_protocol.c are derived from
// Just-a-lurker/CeraLib (MIT license): PROTOCOL.md, cera/codec.py,
// cera/messages.py and tests/vectors.py. This is an independent C
// implementation; no ESP-IDF or BLE dependency, host-compilable.
//
// Frame layout, both directions:
//   [dir] [flags] [length] [checksum] [cmd] [payload ...]
//   dir:      0x7F app -> machine, 0x7E machine -> app
//   flags:    0x00 single, 0x40 first, 0x80 middle, 0xC0 last fragment
//   length:   total bytes of this frame, header included
//   checksum: (sum of all other bytes in the frame) mod 256
// Fragments are frames of their own (own header/checksum, same cmd); a
// fragmented reply is the concatenation of the fragment payloads.
//
// GATT (for the integration layer, not used here): service FFF0,
// notify FFF1 (machine -> app), write-without-response FFF2 (app -> machine).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Direction bytes.
#define CERA_DIR_TO_MACHINE    0x7F // app -> machine
#define CERA_DIR_FROM_MACHINE  0x7E // machine -> app

// Fragment flags.
#define CERA_FLAG_SINGLE       0x00
#define CERA_FLAG_FIRST        0x40
#define CERA_FLAG_MIDDLE       0x80
#define CERA_FLAG_LAST         0xC0

#define CERA_HEADER_LEN        5
#define CERA_MAX_FRAME_LEN     255 // length byte is one byte
#define CERA_MAX_PAYLOAD_LEN   (CERA_MAX_FRAME_LEN - CERA_HEADER_LEN)

// Reassembly buffer capacity. The cmd 0x06 cup-statistics reply is about
// 315 payload bytes (21 fragments in the capture), so 512 leaves headroom.
#define CERA_REASSEMBLY_CAPACITY 512

// Command bytes.
#define CERA_CMD_STATUS          0x00 // empty request starts ~1 Hz heartbeat push
#define CERA_CMD_BREW            0x02 // payload [mode, on]
#define CERA_CMD_SET_CLOCK       0x04 // payload [year-2020, mon, day, wday, h, m, s]
#define CERA_CMD_STATS           0x06 // request [0x00]; reply fragmented, cups/day
#define CERA_CMD_INFO            0x08 // device info, fragmented
#define CERA_CMD_LIMITS          0x15 // reply [0x64?, 0xCC?, target_F]; partly inferred
#define CERA_CMD_TARGET_TEMP     0x16 // payload [target degF]; reply echoes it
#define CERA_CMD_GET_SETTINGS    0x17 // empty request, 12-byte settings reply
#define CERA_CMD_SET_SETTINGS    0x18 // payload [flow, presoak, standstill, ext]
#define CERA_CMD_SET_RESERVATION 0x23 // payload [mode, hour, min, alarm, beep, on]
#define CERA_CMD_GET_RESERVATION 0x24 // empty request, reply = same 6 bytes
#define CERA_CMD_HISTORY         0x19 // seen in captures, meaning unconfirmed

// Brew modes (cmd 0x02 first payload byte). Note: the reservation command
// 0x23 numbers its modes differently (0 = heat+extract, 1 = heat, 2 = extract).
typedef enum {
    CERA_BREW_HEAT_ONLY = 0,        // heat only
    CERA_BREW_HEAT_AND_EXTRACT = 1, // heat and extract
    CERA_BREW_EXTRACT_ONLY = 2,     // extract only
} cera_brew_mode_t;

// Heartbeat state byte (cmd 0x00 payload byte 4). Unknown values may appear;
// cera_heartbeat_t.state keeps the raw byte so callers can compare against
// these constants.
typedef enum {
    CERA_HEARTBEAT_IDLE = 0,
    CERA_HEARTBEAT_HEAT_AND_EXTRACT = 1,
    CERA_HEARTBEAT_EXTRACT_ONLY = 3,
    CERA_HEARTBEAT_HEAT_ONLY = 5,
} cera_heartbeat_state_t;

// Target water temperature range (degC) and flow slider range.
#define CERA_TEMP_MIN_C 38
#define CERA_TEMP_MAX_C 95
#define CERA_FLOW_MIN     1
#define CERA_FLOW_MAX     15
#define CERA_FLOW_DEFAULT 8

// ---------------------------------------------------------------- frames

typedef struct {
    uint8_t dir;              // CERA_DIR_*
    uint8_t flags;            // CERA_FLAG_*
    uint8_t cmd;
    const uint8_t *payload;   // points into the raw buffer passed to decode
    size_t payload_len;
} cera_frame_t;

// Checksum of a frame: sum (mod 256) of every byte except the checksum byte
// itself (index 3). For len <= 3 there is no checksum byte to skip and all
// bytes are summed. Returns 0 for NULL.
uint8_t cera_checksum(const uint8_t *frame, size_t len);

// Encode one single frame app -> machine (dir 0x7F, flags single).
// payload may be NULL only when payload_len is 0.
// Returns the frame length written to out, or 0 on failure (NULL out,
// out_cap too small, payload longer than CERA_MAX_PAYLOAD_LEN).
size_t cera_frame_encode(uint8_t cmd, const uint8_t *payload,
                         size_t payload_len, uint8_t *out, size_t out_cap);

// Encode with explicit dir/flags (e.g. to build fragment frames in tests).
// dir must be CERA_DIR_TO_MACHINE or CERA_DIR_FROM_MACHINE and flags one of
// CERA_FLAG_*; otherwise returns 0.
size_t cera_frame_encode_ex(uint8_t dir, uint8_t flags, uint8_t cmd,
                            const uint8_t *payload, size_t payload_len,
                            uint8_t *out, size_t out_cap);

// Validate and decode one raw frame: checks minimum length, dir byte,
// length byte == len, and checksum. Flags are not validated here (the
// reassembler rejects unknown flag values). On success fills *out_frame
// (payload points into raw; raw must outlive its use) and returns true.
bool cera_frame_decode(const uint8_t *raw, size_t len, cera_frame_t *out_frame);

// ------------------------------------------------------------- reassembly

// One complete message: a single frame, or a reassembled fragmented reply.
typedef struct {
    uint8_t dir;
    uint8_t cmd;
    size_t payload_len;
    uint8_t payload[CERA_REASSEMBLY_CAPACITY];
} cera_message_t;

typedef struct {
    bool active; // a first/middle fragment has been seen, last not yet
    uint8_t dir;
    uint8_t cmd;
    size_t payload_len;
    uint8_t payload[CERA_REASSEMBLY_CAPACITY];
} cera_reassembler_t;

typedef enum {
    CERA_REASSEMBLY_ERROR = -1,
    CERA_REASSEMBLY_INCOMPLETE = 0, // fragment stored, more expected
    CERA_REASSEMBLY_COMPLETE = 1,   // *out_message holds a complete message
} cera_reassembly_result_t;

void cera_reassembler_init(cera_reassembler_t *r);
void cera_reassembler_reset(cera_reassembler_t *r); // drop any partial reply

// Feed one raw frame (one BLE notification) into the reassembler.
//
// - Single frame: copied to *out_message, returns COMPLETE. A single frame
//   arriving mid-fragment-sequence (e.g. a heartbeat during a statistics
//   reply) passes through without disturbing the partial reassembly.
// - First fragment: starts (or restarts, discarding any partial reply).
// - Middle/last fragment: appended; last completes into *out_message.
// - Error (returns ERROR and resets any partial reply): undecodable frame,
//   unknown flags, orphan middle/last (no matching first), dir/cmd mismatch
//   with the fragment in progress, or payload exceeding the capacity.
//   NULL arguments return ERROR without changing state.
// *out_message is written only on COMPLETE.
cera_reassembly_result_t cera_reassembler_feed(cera_reassembler_t *r,
                                               const uint8_t *raw, size_t len,
                                               cera_message_t *out_message);

// -------------------------------------------------------------- heartbeat

// Cmd 0x00 heartbeat payload: 01 <battery?> 03 <temp degC> <state> 00.
// battery_raw is inferred to be battery (0x3C while the app showed 3 of 4
// bars); its scale is not established. temp_c is confirmed degC.
// state is a CERA_HEARTBEAT_* value, kept raw in case of unknown values.
typedef struct {
    uint8_t battery_raw;
    uint8_t temp_c;
    uint8_t state;
} cera_heartbeat_t;

// Parse a heartbeat payload. Requires at least 6 bytes; marker bytes are not
// enforced (matching the reference implementation). Returns false if too
// short or on NULL.
bool cera_heartbeat_parse(const uint8_t *payload, size_t len,
                          cera_heartbeat_t *out);

// Map a running heartbeat state to the brew mode that stops it
// (heat 5 -> mode 0, heat+extract 1 -> mode 1, extract 3 -> mode 2).
// Returns false for idle/unknown states.
bool cera_heartbeat_state_to_brew_mode(uint8_t state, cera_brew_mode_t *out_mode);

// --------------------------------------------------------------- settings

// Cmd 0x17 settings readback (12 bytes):
//   [flow] [presoak] [00] [0a] [standstill] [00] [0a] [ext] [1e] [fa] [01] [0f]
// flow is the 1..15 slider step, presoak/standstill are seconds, ext is the
// raw extraction-time byte (see cera_extraction_raw_to_seconds). The other
// bytes are unknown and kept verbatim in raw.
typedef struct {
    uint8_t flow;
    uint8_t presoak_s;
    uint8_t standstill_s;
    uint8_t extraction_raw;
    uint8_t raw[12];
} cera_settings_t;

// Parse a 12-byte cmd 0x17 reply payload. Returns false on wrong length/NULL.
bool cera_settings_parse(const uint8_t *payload, size_t len,
                         cera_settings_t *out);

// Assemble the 4-byte cmd 0x18 write payload [flow, presoak, standstill, ext]
// (note: differs from the 12-byte readback layout). flow is clamped to
// CERA_FLOW_MIN..CERA_FLOW_MAX. Returns 4, or 0 on NULL / out_cap < 4.
size_t cera_settings_write_payload_fields(uint8_t flow, uint8_t presoak_s,
                                          uint8_t standstill_s,
                                          uint8_t extraction_raw,
                                          uint8_t *out, size_t out_cap);

// Same, from a parsed settings block (read-modify-write round trip).
size_t cera_settings_write_payload(const cera_settings_t *settings,
                                   uint8_t *out, size_t out_cap);

// Clamp a flow slider value to CERA_FLOW_MIN..CERA_FLOW_MAX.
uint8_t cera_flow_clamp(int flow);

// ------------------------------------------------------------- conversion

// Target temperature conversion. The machine takes degF on cmd 0x16/0x15
// while the heartbeat reports degC. c_to_f rounds to nearest
// (90 degC -> 194 = 0xC2, 95 degC -> 203 = 0xCB); no range clamping here.
int cera_temp_c_to_f(int temp_c);
float cera_temp_f_to_c(int temp_f);

// Extraction time. INFERRED from two captured points only (raw 120 -> 120 s,
// raw 140 -> 130 s): seconds = raw / 2 + 60. A third data point is needed to
// confirm; treat values away from 120..140 raw with suspicion.
float cera_extraction_raw_to_seconds(uint8_t extraction_raw);

// Inverse of the inferred formula: raw = 2 * (seconds - 60). seconds is
// clamped to 60..187 (187 s is the largest whole second whose raw value,
// 254, fits in a byte; raw 255 would be 187.5 s) and the result is clamped
// to 0..255.
uint8_t cera_extraction_seconds_to_raw(int seconds);

// -------------------------------------------------------- payload builders
// Each returns the payload length written to out, or 0 on invalid input /
// out_cap too small. Feed the result to cera_frame_encode with the matching
// CERA_CMD_*.

// Cmd 0x04 clock payload [year-2020, month, day, weekday, hour, min, sec].
// weekday follows struct tm's tm_wday directly: Sunday = 0 .. Saturday = 6
// (Saturday = 6 confirmed in captures; Sunday unverified). Ranges are
// validated: year 2020..2275, month 1..12, day 1..31, weekday 0..6,
// hour 0..23, minute/second 0..59.
size_t cera_clock_payload(int year, int month, int day, int weekday,
                          int hour, int minute, int second,
                          uint8_t *out, size_t out_cap);

// Cmd 0x02 brew payload [mode, on]. mode must be a cera_brew_mode_t value.
size_t cera_brew_payload(cera_brew_mode_t mode, bool on,
                         uint8_t *out, size_t out_cap);

// Cmd 0x16 target-temperature payload [target degF]. temp_c is clamped to
// CERA_TEMP_MIN_C..CERA_TEMP_MAX_C (38..95) before conversion.
size_t cera_target_payload(int temp_c, uint8_t *out, size_t out_cap);

// ------------------------------------------------------------ device info

#define CERA_DEVICE_INFO_STRING_CAP 32 // including NUL; longer strings rejected

// Cmd 0x08 device-info payload (after reassembly):
//   [?] len+"0.0.3" len+"0.0.9" len+"PCM03SMAX" 06 02 02 02 02 02
// The first byte (0x18 in the capture) and the tail are not decoded; which
// version string is hardware vs firmware is unresolved.
typedef struct {
    uint8_t first_byte;
    char version_a[CERA_DEVICE_INFO_STRING_CAP];
    char version_b[CERA_DEVICE_INFO_STRING_CAP];
    char model[CERA_DEVICE_INFO_STRING_CAP];
    const uint8_t *tail; // points into the payload passed to parse
    size_t tail_len;
} cera_device_info_t;

// Parse a reassembled cmd 0x08 payload: first byte, then three
// length-prefixed strings, then the remaining tail bytes. Bounds-checked;
// returns false on truncation, overlong strings, or NULL.
bool cera_device_info_parse(const uint8_t *payload, size_t len,
                            cera_device_info_t *out);

#ifdef __cplusplus
}
#endif

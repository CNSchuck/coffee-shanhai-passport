// Timemore Black Mirror DOT (TES017) BLE protocol.
// Source: TIMEMORE-COFFEE/open-scale-protocol v1.0.3 (CC BY 4.0).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// BLE GATT
#define TM_SERVICE_UUID        0xFFF0
#define TM_NOTIFY_UUID         0xFFF1
#define TM_WRITE_UUID          0xFFF2

// Frame
#define TM_FRAME_HEADER_HI     0xA5
#define TM_FRAME_HEADER_LO     0x5A
#define TM_OP_NOTIFY           0x01
#define TM_OP_READ             0x02
#define TM_OP_WRITE            0x03

// Commands
#define TM_CMD_WEIGHT          0x01
#define TM_CMD_TIMER           0x02
#define TM_CMD_BATTERY         0x05
#define TM_CMD_UNIT            0x06
#define TM_CMD_POWER_OFF       0x0B
#define TM_CMD_DEVICE_NAME     0x0C
#define TM_CMD_TARE            0x0D
#define TM_CMD_FW_VERSION      0x10

// Timer write values
#define TM_TIMER_START         0x01
#define TM_TIMER_PAUSE         0x02
#define TM_TIMER_RESET         0x03

// Weight scaling, confirmed on a real DOT (v5.26 log 2026-12-28):
// weight_raw=258 with ~25.8 g on the scale and -567 after lifting the cup,
// so the Int32 weight field is in 0.1 g units (raw 10 == 1.0 g), not
// milligrams. The old mg assumption made every gram threshold 100x too
// high (cup detection / re-arm / manual-tare lock never engaged right).
#ifndef TM_WEIGHT_RAW_PER_GRAM
#define TM_WEIGHT_RAW_PER_GRAM 10
#endif
// Flow scaling, same log: flow_raw=199 at a normal ~2 g/s pour, 593 while
// placing an item, so flow_raw is in 0.01 g/s units (raw 100 == 1.0 g/s),
// not the documented 100 mg/s (which would read 19.9 g/s).
#define TM_FLOW_RAW_PER_GPS 100
#define TM_WEIGHT_TENTHS(raw) ((int32_t)(raw) * 10 / TM_WEIGHT_RAW_PER_GRAM)
#define TM_FLOW_TENTHS(raw) \
    (((int32_t)(raw) >= 0 ? (int32_t)(raw) + 5 : (int32_t)(raw) - 5) / 10)

typedef struct {
    int32_t weight_raw;      // as received, see TM_WEIGHT_RAW_PER_GRAM
    int16_t flow_raw;        // 0.01 g/s units => flow_raw / 100 = g/s
    uint16_t timer_s;        // seconds, 0..3599
    bool overload;
    bool have_weight;
    uint8_t battery_bars;
    uint8_t battery_percent; // 0..100, 0xFF = unknown
    uint8_t timer_state;     // TM_TIMER_* last reported, 0 = unknown
    uint8_t unit;            // 0 = g, 1 = oz, 0xFF = unknown
    uint32_t frames_ok;
    uint32_t frames_crc_ok;  // subset of frames_ok with a verified CRC
    uint32_t frames_crc_bad;
    uint32_t last_frame_ms;
} tm_state_t;

typedef struct {
    uint8_t buf[160];
    size_t len;
} tm_parser_t;

void tm_parser_init(tm_parser_t *p);

// Feed received bytes (may contain partial / multiple frames).
// Updates *state. now_ms is a monotonic millisecond clock for freshness.
void tm_parser_feed(tm_parser_t *p, const uint8_t *data, size_t len,
                    tm_state_t *state, uint32_t now_ms);

// Build a frame into out (needs 8 + payload_len bytes). Returns frame length.
size_t tm_build_frame(uint8_t opcode, uint8_t cmd, const uint8_t *payload,
                      uint16_t payload_len, uint8_t *out, size_t out_cap);

// Convenience builders; each returns frame length written to out.
size_t tm_cmd_tare(uint8_t *out, size_t cap);
size_t tm_cmd_power_off(uint8_t *out, size_t cap);
size_t tm_cmd_timer(uint8_t action, uint8_t *out, size_t cap); // TM_TIMER_*
size_t tm_cmd_read(uint8_t cmd, uint8_t *out, size_t cap);
size_t tm_cmd_set_unit(uint8_t unit, uint8_t *out, size_t cap);

uint16_t tm_crc16(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

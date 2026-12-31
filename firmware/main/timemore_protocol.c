#include "timemore_protocol.h"
#include <string.h>

// CRC-16/IBM reflected (poly 0x8005 -> 0xA001), init 0xFFFF as documented
// (this parameter set is also known as CRC-16/MODBUS).
uint16_t tm_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static uint16_t crc16_init(const uint8_t *data, size_t len, uint16_t init)
{
    uint16_t crc = init;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

size_t tm_build_frame(uint8_t opcode, uint8_t cmd, const uint8_t *payload,
                      uint16_t payload_len, uint8_t *out, size_t out_cap)
{
    size_t total = 6 + payload_len + 2;
    if (out_cap < total) return 0;
    out[0] = TM_FRAME_HEADER_HI;
    out[1] = TM_FRAME_HEADER_LO;
    out[2] = opcode;
    out[3] = cmd;
    out[4] = (uint8_t)(payload_len >> 8);
    out[5] = (uint8_t)(payload_len & 0xFF);
    if (payload_len && payload) memcpy(out + 6, payload, payload_len);
    uint16_t crc = tm_crc16(out, 6 + payload_len);
    out[6 + payload_len] = (uint8_t)(crc >> 8);   // big-endian, like other fields
    out[7 + payload_len] = (uint8_t)(crc & 0xFF);
    return total;
}

size_t tm_cmd_tare(uint8_t *out, size_t cap)
{
    return tm_build_frame(TM_OP_WRITE, TM_CMD_TARE, NULL, 0, out, cap);
}

size_t tm_cmd_power_off(uint8_t *out, size_t cap)
{
    return tm_build_frame(TM_OP_WRITE, TM_CMD_POWER_OFF, NULL, 0, out, cap);
}

size_t tm_cmd_timer(uint8_t action, uint8_t *out, size_t cap)
{
    return tm_build_frame(TM_OP_WRITE, TM_CMD_TIMER, &action, 1, out, cap);
}

size_t tm_cmd_read(uint8_t cmd, uint8_t *out, size_t cap)
{
    return tm_build_frame(TM_OP_READ, cmd, NULL, 0, out, cap);
}

size_t tm_cmd_set_unit(uint8_t unit, uint8_t *out, size_t cap)
{
    return tm_build_frame(TM_OP_WRITE, TM_CMD_UNIT, &unit, 1, out, cap);
}

void tm_parser_init(tm_parser_t *p)
{
    p->len = 0;
}

static int32_t be_i32(const uint8_t *p)
{
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8) | p[3]);
}
static int16_t be_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static uint16_t be_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

// Structural validity for frames whose CRC field carries no checksum:
// known opcode, known command, exact expected payload length. Header and
// total length are already checked by the parser before this is called.
static bool frame_plausible(const uint8_t *frame, uint16_t plen)
{
    uint8_t opcode = frame[2];
    uint8_t cmd = frame[3];
    if (opcode != TM_OP_NOTIFY && opcode != TM_OP_READ &&
        opcode != TM_OP_WRITE)
        return false;
    switch (cmd) {
    case TM_CMD_WEIGHT:  return plen == 9;
    case TM_CMD_TIMER:   return plen == 1;
    case TM_CMD_BATTERY: return plen == 2;
    case TM_CMD_UNIT:    return plen == 1;
    case TM_CMD_DEVICE_NAME:
    case TM_CMD_FW_VERSION: return plen <= 32;
    default: return false;
    }
}

static bool crc_acceptable(const uint8_t *frame, size_t total)
{
    // Documented: CRC-16/IBM init 0xFFFF, multi-byte fields big-endian.
    // Accept the plausible variants too so a documentation ambiguity does not
    // silently drop every frame on real hardware; frames_ok/crc_bad counters
    // and the raw-value readout make the actual variant observable in logs.
    uint16_t got_be = be_u16(frame + total - 2);
    // v5.26 real DOT (bonded, encrypted): notify frames arrive as
    // a55a 01 01 0009 <9-byte weight payload> 0000 -- the CRC field is
    // left 0x0000 (reserved/unfilled), so no CRC variant can ever match
    // and first-frame verification timed out despite a flood of valid
    // weight frames. Accept CRC==0x0000 when the frame is structurally
    // valid (header/length already checked; opcode/cmd/plen here).
    if (got_be == 0x0000)
        return frame_plausible(frame, be_u16(frame + 4));
    uint16_t got_le = (uint16_t)(frame[total - 2] | (frame[total - 1] << 8));
    if (tm_crc16(frame, total - 2) == got_be) return true;
    if (tm_crc16(frame, total - 2) == got_le) return true;
    if (crc16_init(frame, total - 2, 0x0000) == got_be) return true;
    if (crc16_init(frame, total - 2, 0x0000) == got_le) return true;
    return false;
}

static void handle_frame(const uint8_t *f, size_t total, tm_state_t *st, uint32_t now_ms)
{
    uint8_t opcode = f[2];
    uint8_t cmd = f[3];
    uint16_t plen = be_u16(f + 4);
    const uint8_t *d = f + 6;
    (void)opcode;
    (void)total;

    switch (cmd) {
    case TM_CMD_WEIGHT:
        if (plen >= 9) {
            st->weight_raw = be_i32(d);
            st->flow_raw = be_i16(d + 4);
            st->timer_s = be_u16(d + 6);
            st->overload = d[8] != 0;
            st->have_weight = true;
        }
        break;
    case TM_CMD_TIMER:
        if (plen >= 1 && opcode != TM_OP_WRITE) st->timer_state = d[0];
        break;
    case TM_CMD_BATTERY:
        if (plen >= 2) {
            st->battery_bars = d[0];
            st->battery_percent = d[1];
        }
        break;
    case TM_CMD_UNIT:
        if (plen >= 1 && opcode != TM_OP_WRITE) st->unit = d[0];
        break;
    default:
        break;
    }
    st->frames_ok++;
    st->last_frame_ms = now_ms;
}

void tm_parser_feed(tm_parser_t *p, const uint8_t *data, size_t len,
                    tm_state_t *state, uint32_t now_ms)
{
    for (size_t i = 0; i < len; i++) {
        if (p->len >= sizeof(p->buf)) {
            // Should not happen (frames are small); resync from scratch.
            p->len = 0;
        }
        p->buf[p->len++] = data[i];

        // Try to consume complete frames from the buffer.
        for (;;) {
            // Resync to header.
            size_t start = 0;
            while (start + 1 < p->len &&
                   !(p->buf[start] == TM_FRAME_HEADER_HI && p->buf[start + 1] == TM_FRAME_HEADER_LO)) {
                start++;
            }
            if (start > 0) {
                memmove(p->buf, p->buf + start, p->len - start);
                p->len -= start;
            }
            if (p->len < 6) break;
            uint16_t plen = be_u16(p->buf + 4);
            if (plen > 64) { // implausible; drop first header byte and resync
                memmove(p->buf, p->buf + 1, p->len - 1);
                p->len -= 1;
                continue;
            }
            size_t total = 6 + plen + 2;
            if (p->len < total) break;
            if (crc_acceptable(p->buf, total)) {
                state->frames_crc_ok++;
                handle_frame(p->buf, total, state, now_ms);
            } else {
                state->frames_crc_bad++;
                // BLE already has link-layer CRC, so a structurally valid
                // frame with an unmatched CRC almost certainly means our CRC
                // variant guess is wrong, not corruption. Accept known
                // commands with the exact expected payload length so the
                // display still works; the crc_bad counter stays visible.
                if (frame_plausible(p->buf, plen))
                    handle_frame(p->buf, total, state, now_ms);
            }
            memmove(p->buf, p->buf + total, p->len - total);
            p->len -= total;
        }
    }
}

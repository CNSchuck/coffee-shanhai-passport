// CERA58 / PCM03-family protocol pure logic. See cera_protocol.h.
// Protocol facts derived from Just-a-lurker/CeraLib (MIT license).
#include "cera_protocol.h"

#include <string.h>

// ---------------------------------------------------------------- frames

uint8_t cera_checksum(const uint8_t *frame, size_t len)
{
    if (frame == NULL) {
        return 0;
    }
    unsigned sum = 0;
    for (size_t i = 0; i < len; i++) {
        if (i == 3) {
            continue; // the checksum byte itself
        }
        sum += frame[i];
    }
    return (uint8_t)(sum & 0xFF);
}

size_t cera_frame_encode_ex(uint8_t dir, uint8_t flags, uint8_t cmd,
                            const uint8_t *payload, size_t payload_len,
                            uint8_t *out, size_t out_cap)
{
    if (out == NULL || (payload == NULL && payload_len > 0)) {
        return 0;
    }
    if (dir != CERA_DIR_TO_MACHINE && dir != CERA_DIR_FROM_MACHINE) {
        return 0;
    }
    if (flags != CERA_FLAG_SINGLE && flags != CERA_FLAG_FIRST &&
        flags != CERA_FLAG_MIDDLE && flags != CERA_FLAG_LAST) {
        return 0;
    }
    if (payload_len > CERA_MAX_PAYLOAD_LEN) {
        return 0;
    }
    size_t total = CERA_HEADER_LEN + payload_len;
    if (out_cap < total) {
        return 0;
    }
    out[0] = dir;
    out[1] = flags;
    out[2] = (uint8_t)total;
    out[3] = 0;
    out[4] = cmd;
    if (payload_len > 0) {
        memcpy(out + CERA_HEADER_LEN, payload, payload_len);
    }
    out[3] = cera_checksum(out, total);
    return total;
}

size_t cera_frame_encode(uint8_t cmd, const uint8_t *payload,
                         size_t payload_len, uint8_t *out, size_t out_cap)
{
    return cera_frame_encode_ex(CERA_DIR_TO_MACHINE, CERA_FLAG_SINGLE, cmd,
                                payload, payload_len, out, out_cap);
}

bool cera_frame_decode(const uint8_t *raw, size_t len, cera_frame_t *out_frame)
{
    if (raw == NULL || out_frame == NULL) {
        return false;
    }
    if (len < CERA_HEADER_LEN || len > CERA_MAX_FRAME_LEN) {
        return false;
    }
    if (raw[0] != CERA_DIR_TO_MACHINE && raw[0] != CERA_DIR_FROM_MACHINE) {
        return false;
    }
    if (raw[2] != len) {
        return false;
    }
    if (raw[3] != cera_checksum(raw, len)) {
        return false;
    }
    out_frame->dir = raw[0];
    out_frame->flags = raw[1];
    out_frame->cmd = raw[4];
    out_frame->payload = raw + CERA_HEADER_LEN;
    out_frame->payload_len = len - CERA_HEADER_LEN;
    return true;
}

// ------------------------------------------------------------- reassembly

void cera_reassembler_init(cera_reassembler_t *r)
{
    if (r != NULL) {
        memset(r, 0, sizeof(*r));
    }
}

void cera_reassembler_reset(cera_reassembler_t *r)
{
    if (r != NULL) {
        r->active = false;
        r->dir = 0;
        r->cmd = 0;
        r->payload_len = 0;
    }
}

static cera_reassembly_result_t reassembler_error(cera_reassembler_t *r)
{
    cera_reassembler_reset(r);
    return CERA_REASSEMBLY_ERROR;
}

cera_reassembly_result_t cera_reassembler_feed(cera_reassembler_t *r,
                                               const uint8_t *raw, size_t len,
                                               cera_message_t *out_message)
{
    if (r == NULL || raw == NULL || out_message == NULL) {
        return CERA_REASSEMBLY_ERROR; // argument error: state untouched
    }
    cera_frame_t frame;
    if (!cera_frame_decode(raw, len, &frame)) {
        return reassembler_error(r);
    }

    if (frame.flags == CERA_FLAG_SINGLE) {
        // Pass through without disturbing a partial fragmented reply.
        out_message->dir = frame.dir;
        out_message->cmd = frame.cmd;
        out_message->payload_len = frame.payload_len;
        memcpy(out_message->payload, frame.payload, frame.payload_len);
        return CERA_REASSEMBLY_COMPLETE;
    }

    if (frame.flags == CERA_FLAG_FIRST) {
        // Start, discarding any partial reply (its last fragment was lost).
        r->active = true;
        r->dir = frame.dir;
        r->cmd = frame.cmd;
        r->payload_len = frame.payload_len;
        memcpy(r->payload, frame.payload, frame.payload_len);
        return CERA_REASSEMBLY_INCOMPLETE;
    }

    if (frame.flags != CERA_FLAG_MIDDLE && frame.flags != CERA_FLAG_LAST) {
        return reassembler_error(r); // unknown flags
    }
    if (!r->active || frame.dir != r->dir || frame.cmd != r->cmd) {
        return reassembler_error(r); // orphan fragment / cmd mismatch
    }
    if (r->payload_len + frame.payload_len > CERA_REASSEMBLY_CAPACITY) {
        return reassembler_error(r); // reply larger than the buffer
    }
    memcpy(r->payload + r->payload_len, frame.payload, frame.payload_len);
    r->payload_len += frame.payload_len;

    if (frame.flags == CERA_FLAG_MIDDLE) {
        return CERA_REASSEMBLY_INCOMPLETE;
    }
    // Last fragment: hand over the reassembled message and reset.
    out_message->dir = r->dir;
    out_message->cmd = r->cmd;
    out_message->payload_len = r->payload_len;
    memcpy(out_message->payload, r->payload, r->payload_len);
    cera_reassembler_reset(r);
    return CERA_REASSEMBLY_COMPLETE;
}

// -------------------------------------------------------------- heartbeat

bool cera_heartbeat_parse(const uint8_t *payload, size_t len,
                          cera_heartbeat_t *out)
{
    if (payload == NULL || out == NULL || len < 6) {
        return false;
    }
    // payload: 01 <battery?> 03 <temp degC> <state> 00
    out->battery_raw = payload[1];
    out->temp_c = payload[3];
    out->state = payload[4];
    return true;
}

bool cera_heartbeat_state_to_brew_mode(uint8_t state, cera_brew_mode_t *out_mode)
{
    if (out_mode == NULL) {
        return false;
    }
    switch (state) {
    case CERA_HEARTBEAT_HEAT_ONLY:
        *out_mode = CERA_BREW_HEAT_ONLY;
        return true;
    case CERA_HEARTBEAT_HEAT_AND_EXTRACT:
        *out_mode = CERA_BREW_HEAT_AND_EXTRACT;
        return true;
    case CERA_HEARTBEAT_EXTRACT_ONLY:
        *out_mode = CERA_BREW_EXTRACT_ONLY;
        return true;
    default:
        return false;
    }
}

// --------------------------------------------------------------- settings

bool cera_settings_parse(const uint8_t *payload, size_t len,
                         cera_settings_t *out)
{
    if (payload == NULL || out == NULL || len != 12) {
        return false;
    }
    // [flow] [presoak] [00] [0a] [standstill] [00] [0a] [ext] [1e] [fa] [01] [0f]
    out->flow = payload[0];
    out->presoak_s = payload[1];
    out->standstill_s = payload[4];
    out->extraction_raw = payload[7];
    memcpy(out->raw, payload, sizeof(out->raw));
    return true;
}

uint8_t cera_flow_clamp(int flow)
{
    if (flow < CERA_FLOW_MIN) {
        return CERA_FLOW_MIN;
    }
    if (flow > CERA_FLOW_MAX) {
        return CERA_FLOW_MAX;
    }
    return (uint8_t)flow;
}

size_t cera_settings_write_payload_fields(uint8_t flow, uint8_t presoak_s,
                                          uint8_t standstill_s,
                                          uint8_t extraction_raw,
                                          uint8_t *out, size_t out_cap)
{
    if (out == NULL || out_cap < 4) {
        return 0;
    }
    out[0] = cera_flow_clamp(flow);
    out[1] = presoak_s;
    out[2] = standstill_s;
    out[3] = extraction_raw;
    return 4;
}

size_t cera_settings_write_payload(const cera_settings_t *settings,
                                   uint8_t *out, size_t out_cap)
{
    if (settings == NULL) {
        return 0;
    }
    return cera_settings_write_payload_fields(
        settings->flow, settings->presoak_s, settings->standstill_s,
        settings->extraction_raw, out, out_cap);
}

// ------------------------------------------------------------- conversion

int cera_temp_c_to_f(int temp_c)
{
    // round(temp_c * 9/5 + 32) in integer arithmetic. temp_c * 9/5 never
    // lands exactly on .5, so adding 2 before dividing by 5 rounds to
    // nearest for both signs (mirrored for negative numerators).
    int num = temp_c * 9 + 160; // (temp_c * 9/5 + 32) * 5
    if (num >= 0) {
        return (num + 2) / 5;
    }
    return -((-num + 2) / 5);
}

float cera_temp_f_to_c(int temp_f)
{
    return (float)(temp_f - 32) * 5.0f / 9.0f;
}

float cera_extraction_raw_to_seconds(uint8_t extraction_raw)
{
    // INFERRED from two points only: raw 120 -> 120 s, raw 140 -> 130 s.
    return extraction_raw / 2.0f + 60.0f;
}

uint8_t cera_extraction_seconds_to_raw(int seconds)
{
    // Inverse of the inferred formula above, with clamping.
    if (seconds < 60) {
        seconds = 60;
    }
    if (seconds > 187) {
        seconds = 187;
    }
    int raw = 2 * (seconds - 60);
    if (raw < 0) {
        raw = 0;
    }
    if (raw > 255) {
        raw = 255;
    }
    return (uint8_t)raw;
}

// -------------------------------------------------------- payload builders

size_t cera_clock_payload(int year, int month, int day, int weekday,
                          int hour, int minute, int second,
                          uint8_t *out, size_t out_cap)
{
    if (out == NULL || out_cap < 7) {
        return 0;
    }
    if (year < 2020 || year > 2020 + 255 || month < 1 || month > 12 ||
        day < 1 || day > 31 || weekday < 0 || weekday > 6 || hour < 0 ||
        hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
        return 0;
    }
    out[0] = (uint8_t)(year - 2020);
    out[1] = (uint8_t)month;
    out[2] = (uint8_t)day;
    out[3] = (uint8_t)weekday; // tm_wday: Sunday = 0 .. Saturday = 6
    out[4] = (uint8_t)hour;
    out[5] = (uint8_t)minute;
    out[6] = (uint8_t)second;
    return 7;
}

size_t cera_brew_payload(cera_brew_mode_t mode, bool on,
                         uint8_t *out, size_t out_cap)
{
    if (out == NULL || out_cap < 2) {
        return 0;
    }
    if (mode != CERA_BREW_HEAT_ONLY && mode != CERA_BREW_HEAT_AND_EXTRACT &&
        mode != CERA_BREW_EXTRACT_ONLY) {
        return 0;
    }
    out[0] = (uint8_t)mode;
    out[1] = on ? 1 : 0;
    return 2;
}

size_t cera_target_payload(int temp_c, uint8_t *out, size_t out_cap)
{
    if (out == NULL || out_cap < 1) {
        return 0;
    }
    if (temp_c < CERA_TEMP_MIN_C) {
        temp_c = CERA_TEMP_MIN_C;
    }
    if (temp_c > CERA_TEMP_MAX_C) {
        temp_c = CERA_TEMP_MAX_C;
    }
    out[0] = (uint8_t)cera_temp_c_to_f(temp_c);
    return 1;
}

// ------------------------------------------------------------ device info

bool cera_device_info_parse(const uint8_t *payload, size_t len,
                            cera_device_info_t *out)
{
    if (payload == NULL || out == NULL || len < 1) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->first_byte = payload[0];
    char *strings[3] = {out->version_a, out->version_b, out->model};
    size_t pos = 1; // first byte meaning unknown (0x18 in the capture)
    for (int i = 0; i < 3; i++) {
        if (pos >= len) {
            return false;
        }
        size_t n = payload[pos];
        if (n >= CERA_DEVICE_INFO_STRING_CAP || pos + 1 + n > len) {
            return false;
        }
        memcpy(strings[i], payload + pos + 1, n);
        strings[i][n] = '\0';
        pos += 1 + n;
    }
    out->tail = payload + pos;
    out->tail_len = len - pos;
    return true;
}

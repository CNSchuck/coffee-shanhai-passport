// Host tests for main/cera_protocol.c.
// Captured vectors (TX frames, RX heartbeats/settings, FRAGMENT_RUNS) are
// from Just-a-lurker/CeraLib (MIT license), tests/vectors.py: real ATT
// values from a PCM03SMAX session, protocol bytes only.
// Build: gcc -std=c11 -Wall -Wextra -I firmware/main
//          firmware/main/cera_protocol.c firmware/tests/test_cera_protocol.c
#include "cera_protocol.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>

static size_t hex_to_bytes(const char *hex, uint8_t *out, size_t cap)
{
    size_t n = strlen(hex) / 2;
    assert(strlen(hex) % 2 == 0 && n <= cap);
    for (size_t i = 0; i < n; i++) {
        unsigned v;
        assert(sscanf(hex + 2 * i, "%2x", &v) == 1);
        out[i] = (uint8_t)v;
    }
    return n;
}

// Assert that encoding cmd+payload reproduces the captured frame exactly.
static void assert_encode_matches(uint8_t cmd, const uint8_t *payload,
                                  size_t payload_len, const char *frame_hex)
{
    uint8_t want[64], got[64];
    size_t want_len = hex_to_bytes(frame_hex, want, sizeof want);
    size_t got_len = cera_frame_encode(cmd, payload, payload_len, got, sizeof got);
    assert(got_len == want_len && memcmp(got, want, want_len) == 0);
}

// All captured app -> machine frames (ceralib/tests/vectors.py TX).
static const char *const TX[] = {
    "7f000cf604060b0e060d1a1b", "7f00059915", "7f00059b17", "7f0005a824",
    "7f00058c08", "7f00068b0600", "7f00058400", "7f00066716cc",
    "7f00066616cb", "7f000789020001", "7f000788020000", "7f0009211809000078",
    "7f0009201808000078", "7f000bae23000000000001", "7f000bad23000000000000",
    "7f00059d19", "7f000cea04060b0e060d2801", "7f00065d16c2",
    "7f000927180f000078", "7f0009211808010078", "7f0009211808000178",
    "7f000934180800008c", "7f00078b020201", "7f00078a020200",
    "7f00078a020101", "7f000789020100",
};

// FRAGMENT_RUNS[0]: cmd 0x08 device info, 2 fragments.
static const char *const FRAG_INFO[] = {
    "7e401439081805302e302e3305302e302e390950",
    "7ec0139508434d3033534d4158060202020202",
};

// FRAGMENT_RUNS[1]: cmd 0x06 cup statistics, 21 fragments, 315 payload bytes.
static const char *const FRAG_STATS[] = {
    "7e40141506013901000000000001010000000000",
    "7e80143006000000020202020202020202020202",
    "7e80142e06020202020203020201010300000000",
    "7e80141806000000000000000000000000000000",
    "7e80141806000000000000000000000000000000",
    "7e80141a06000000000000000000000000000002",
    "7e80143706030202020202020202020202020202",
    "7e80142506020101000100010102010100000101",
    "7e80142406010101000001010001010101010101",
    "7e80142906010101010202010101010101010101",
    "7e80142706010101010101010101010101010101",
    "7e80142906010100000101010101010201010401",
    "7e80142906010101010101010101010201010201",
    "7e80142706000101010101010102010101010101",
    "7e80141b06000101000100000000000000000000",
    "7e80141906000000000001000000000000000000",
    "7e80142106000001000000010000000003010201",
    "7e80141d06000104000000000000000000000000",
    "7e80141806000000000000000000000000000000",
    "7e80141806000000000000000000000000000000",
    "7ec0145a06000000000000000000000000000002",
};

static void test_tx_encode(void)
{
    // Every captured TX frame: decode, then re-encode cmd+payload and
    // require byte-for-byte reproduction (covers checksum too).
    for (size_t i = 0; i < sizeof TX / sizeof TX[0]; i++) {
        uint8_t raw[64];
        size_t len = hex_to_bytes(TX[i], raw, sizeof raw);
        cera_frame_t f;
        assert(cera_frame_decode(raw, len, &f));
        assert(f.dir == CERA_DIR_TO_MACHINE && f.flags == CERA_FLAG_SINGLE);
        assert(raw[3] == cera_checksum(raw, len));
        assert_encode_matches(f.cmd, f.payload, f.payload_len, TX[i]);
    }
    printf("tx encode: %zu frames reproduced\n", sizeof TX / sizeof TX[0]);

    // Encode failures: too-small output, oversized payload, NULL payload.
    uint8_t out[8], big[CERA_MAX_PAYLOAD_LEN + 1] = {0};
    assert(cera_frame_encode(CERA_CMD_STATUS, NULL, 0, out, 4) == 0);
    assert(cera_frame_encode(CERA_CMD_STATUS, big, sizeof big, out, sizeof out) == 0);
    assert(cera_frame_encode(CERA_CMD_STATUS, NULL, 1, out, sizeof out) == 0);
    assert(cera_frame_encode(CERA_CMD_STATUS, NULL, 0, NULL, 8) == 0);
}

static void test_decode_rejects(void)
{
    uint8_t raw[64];
    size_t len = hex_to_bytes("7e000bea00013c03210000", raw, sizeof raw);
    cera_frame_t f;
    assert(cera_frame_decode(raw, len, &f));

    uint8_t bad[64];
    memcpy(bad, raw, len);
    bad[3] ^= 0xFF; // corrupted checksum
    assert(!cera_frame_decode(bad, len, &f));

    memcpy(bad, raw, len);
    bad[5] ^= 0x01; // corrupted payload -> checksum mismatch
    assert(!cera_frame_decode(bad, len, &f));

    memcpy(bad, raw, len);
    bad[0] = 0x7D; // bad direction byte
    bad[3] = cera_checksum(bad, len);
    assert(!cera_frame_decode(bad, len, &f));

    assert(!cera_frame_decode(raw, len - 1, &f)); // length byte != actual
    assert(!cera_frame_decode(raw, 4, &f));       // shorter than header
    assert(!cera_frame_decode(NULL, len, &f));
    assert(!cera_frame_decode(raw, len, NULL));
    printf("decode rejects: checksum/dir/length ok\n");
}

static cera_heartbeat_t parse_heartbeat_frame(const char *frame_hex)
{
    uint8_t raw[64];
    size_t len = hex_to_bytes(frame_hex, raw, sizeof raw);
    cera_frame_t f;
    assert(cera_frame_decode(raw, len, &f));
    assert(f.dir == CERA_DIR_FROM_MACHINE && f.cmd == CERA_CMD_STATUS);
    cera_heartbeat_t hb;
    assert(cera_heartbeat_parse(f.payload, f.payload_len, &hb));
    return hb;
}

static void test_heartbeat(void)
{
    cera_heartbeat_t hb;

    hb = parse_heartbeat_frame("7e000bea00013c03210000"); // idle, 33 C
    assert(hb.battery_raw == 0x3C && hb.temp_c == 33);
    assert(hb.state == CERA_HEARTBEAT_IDLE);

    hb = parse_heartbeat_frame("7e000bee00013c03200500"); // heating, 32 C
    assert(hb.temp_c == 32 && hb.state == CERA_HEARTBEAT_HEAT_ONLY);

    hb = parse_heartbeat_frame("7e000bec00013c03200300"); // extracting
    assert(hb.state == CERA_HEARTBEAT_EXTRACT_ONLY);

    hb = parse_heartbeat_frame("7e000bea00013c03200100"); // heat + extract
    assert(hb.state == CERA_HEARTBEAT_HEAT_AND_EXTRACT);

    // State -> stop mode mapping.
    cera_brew_mode_t mode;
    assert(cera_heartbeat_state_to_brew_mode(CERA_HEARTBEAT_HEAT_ONLY, &mode));
    assert(mode == CERA_BREW_HEAT_ONLY);
    assert(cera_heartbeat_state_to_brew_mode(CERA_HEARTBEAT_HEAT_AND_EXTRACT, &mode));
    assert(mode == CERA_BREW_HEAT_AND_EXTRACT);
    assert(cera_heartbeat_state_to_brew_mode(CERA_HEARTBEAT_EXTRACT_ONLY, &mode));
    assert(mode == CERA_BREW_EXTRACT_ONLY);
    assert(!cera_heartbeat_state_to_brew_mode(CERA_HEARTBEAT_IDLE, &mode));

    uint8_t short_payload[5] = {0x01, 0x3C, 0x03, 0x21, 0x00};
    assert(!cera_heartbeat_parse(short_payload, sizeof short_payload, &hb));
    printf("heartbeat: idle/heat/extract/heat+extract ok\n");
}

static cera_settings_t parse_settings_frame(const char *frame_hex)
{
    uint8_t raw[64];
    size_t len = hex_to_bytes(frame_hex, raw, sizeof raw);
    cera_frame_t f;
    assert(cera_frame_decode(raw, len, &f));
    assert(f.cmd == CERA_CMD_GET_SETTINGS && f.payload_len == 12);
    cera_settings_t s;
    assert(cera_settings_parse(f.payload, f.payload_len, &s));
    return s;
}

static void test_settings(void)
{
    // 17 readback: [flow] [presoak] 00 0a [standstill] 00 0a [ext] 1e fa 01 0f
    cera_settings_t s = parse_settings_frame("7e001162170800000a00000a781efa010f");
    assert(s.flow == 8 && s.presoak_s == 0 && s.standstill_s == 0);
    assert(s.extraction_raw == 0x78);
    assert(s.raw[3] == 0x0A && s.raw[6] == 0x0A && s.raw[8] == 0x1E);

    // Variants isolate each field position.
    s = parse_settings_frame("7e001163170801000a00000a781efa010f");
    assert(s.presoak_s == 1 && s.standstill_s == 0);
    s = parse_settings_frame("7e001163170800000a01000a781efa010f");
    assert(s.presoak_s == 0 && s.standstill_s == 1);
    s = parse_settings_frame("7e001176170800000a00000a8c1efa010f");
    assert(s.extraction_raw == 0x8C);
    s = parse_settings_frame("7e001169170f00000a00000a781efa010f");
    assert(s.flow == 15);

    uint8_t short_payload[11] = {0};
    assert(!cera_settings_parse(short_payload, sizeof short_payload, &s));

    // 18 write payload [flow, presoak, standstill, ext], frames as captured.
    uint8_t p[4];
    assert(cera_settings_write_payload_fields(8, 0, 0, 0x78, p, sizeof p) == 4);
    assert_encode_matches(CERA_CMD_SET_SETTINGS, p, 4, "7f0009201808000078");
    assert(cera_settings_write_payload_fields(9, 0, 0, 0x78, p, sizeof p) == 4);
    assert_encode_matches(CERA_CMD_SET_SETTINGS, p, 4, "7f0009211809000078");
    assert(cera_settings_write_payload_fields(8, 1, 0, 0x78, p, sizeof p) == 4);
    assert_encode_matches(CERA_CMD_SET_SETTINGS, p, 4, "7f0009211808010078");
    assert(cera_settings_write_payload_fields(8, 0, 1, 0x78, p, sizeof p) == 4);
    assert_encode_matches(CERA_CMD_SET_SETTINGS, p, 4, "7f0009211808000178");
    assert(cera_settings_write_payload_fields(8, 0, 0, 0x8C, p, sizeof p) == 4);
    assert_encode_matches(CERA_CMD_SET_SETTINGS, p, 4, "7f000934180800008c");

    // Read-modify-write round trip through the struct.
    s = parse_settings_frame("7e001162170800000a00000a781efa010f");
    assert(cera_settings_write_payload(&s, p, sizeof p) == 4);
    assert_encode_matches(CERA_CMD_SET_SETTINGS, p, 4, "7f0009201808000078");

    // Flow clamping.
    assert(cera_flow_clamp(0) == CERA_FLOW_MIN);
    assert(cera_flow_clamp(99) == CERA_FLOW_MAX);
    assert(cera_settings_write_payload_fields(0, 0, 0, 0x78, p, sizeof p) == 4);
    assert(p[0] == 1);
    printf("settings: 17 parse + 18 write ok\n");
}

static void test_temperature_and_extraction(void)
{
    assert(cera_temp_c_to_f(90) == 0xC2); // 194 F, captured
    assert(cera_temp_c_to_f(95) == 0xCB); // 203 F, captured
    assert(cera_temp_f_to_c(0xC2) == 90.0f);
    assert(cera_temp_f_to_c(0xCB) == 95.0f);

    uint8_t p[1];
    assert(cera_target_payload(90, p, sizeof p) == 1 && p[0] == 0xC2);
    assert_encode_matches(CERA_CMD_TARGET_TEMP, p, 1, "7f00065d16c2");
    assert(cera_target_payload(95, p, sizeof p) == 1 && p[0] == 0xCB);
    assert_encode_matches(CERA_CMD_TARGET_TEMP, p, 1, "7f00066616cb");
    // Out-of-range targets clamp to 38..95 C.
    assert(cera_target_payload(100, p, sizeof p) == 1 && p[0] == 0xCB);
    assert(cera_target_payload(0, p, sizeof p) == 1);
    assert(p[0] == (uint8_t)cera_temp_c_to_f(CERA_TEMP_MIN_C));

    // Extraction time (inferred formula seconds = raw/2 + 60).
    assert(cera_extraction_raw_to_seconds(120) == 120.0f);
    assert(cera_extraction_raw_to_seconds(140) == 130.0f);
    assert(cera_extraction_seconds_to_raw(120) == 120);
    assert(cera_extraction_seconds_to_raw(130) == 140);
    assert(cera_extraction_seconds_to_raw(60) == 0);
    assert(cera_extraction_seconds_to_raw(30) == 0);    // clamped low
    assert(cera_extraction_seconds_to_raw(187) == 254);
    assert(cera_extraction_seconds_to_raw(9999) == 254); // clamped high
    printf("temperature/extraction conversion ok\n");
}

static void test_brew_and_clock(void)
{
    // 02 three modes, start/stop, frames as captured.
    static const struct { cera_brew_mode_t mode; int on; const char *hex; } cases[] = {
        {CERA_BREW_HEAT_ONLY, 1, "7f000789020001"},
        {CERA_BREW_HEAT_ONLY, 0, "7f000788020000"},
        {CERA_BREW_HEAT_AND_EXTRACT, 1, "7f00078a020101"},
        {CERA_BREW_HEAT_AND_EXTRACT, 0, "7f000789020100"},
        {CERA_BREW_EXTRACT_ONLY, 1, "7f00078b020201"},
        {CERA_BREW_EXTRACT_ONLY, 0, "7f00078a020200"},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        uint8_t p[2];
        assert(cera_brew_payload(cases[i].mode, cases[i].on, p, sizeof p) == 2);
        assert(p[0] == (uint8_t)cases[i].mode && p[1] == cases[i].on);
        assert_encode_matches(CERA_CMD_BREW, p, 2, cases[i].hex);
    }
    uint8_t p2[2];
    assert(cera_brew_payload((cera_brew_mode_t)3, true, p2, sizeof p2) == 0);

    // 04 clock: 2026-11-14 Saturday (tm_wday 6) 13:26:27, as captured.
    uint8_t p[7];
    assert(cera_clock_payload(2026, 11, 14, 6, 13, 26, 27, p, sizeof p) == 7);
    assert(p[0] == 6 && p[1] == 11 && p[2] == 14 && p[3] == 6);
    assert_encode_matches(CERA_CMD_SET_CLOCK, p, 7, "7f000cf604060b0e060d1a1b");
    assert(cera_clock_payload(2026, 11, 14, 7, 13, 26, 27, p, sizeof p) == 0);
    assert(cera_clock_payload(2019, 11, 14, 6, 13, 26, 27, p, sizeof p) == 0);
    assert(cera_clock_payload(2026, 13, 14, 6, 13, 26, 27, p, sizeof p) == 0);
    printf("brew modes + clock payload ok\n");
}

static cera_reassembly_result_t feed_hex(cera_reassembler_t *r,
                                         const char *frame_hex,
                                         cera_message_t *msg)
{
    uint8_t raw[64];
    size_t len = hex_to_bytes(frame_hex, raw, sizeof raw);
    return cera_reassembler_feed(r, raw, len, msg);
}

static void test_reassembly(void)
{
    cera_reassembler_t r;
    cera_message_t msg;

    // Run 1: device info (08), 2 fragments -> 29 payload bytes.
    cera_reassembler_init(&r);
    assert(feed_hex(&r, FRAG_INFO[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    assert(feed_hex(&r, FRAG_INFO[1], &msg) == CERA_REASSEMBLY_COMPLETE);
    assert(msg.dir == CERA_DIR_FROM_MACHINE && msg.cmd == CERA_CMD_INFO);
    assert(msg.payload_len == 29);

    cera_device_info_t info;
    assert(cera_device_info_parse(msg.payload, msg.payload_len, &info));
    assert(info.first_byte == 0x18);
    assert(strcmp(info.version_a, "0.0.3") == 0);
    assert(strcmp(info.version_b, "0.0.9") == 0);
    assert(strcmp(info.model, "PCM03SMAX") == 0);
    static const uint8_t want_tail[] = {0x06, 0x02, 0x02, 0x02, 0x02, 0x02};
    assert(info.tail_len == sizeof want_tail);
    assert(memcmp(info.tail, want_tail, sizeof want_tail) == 0);
    assert(!cera_device_info_parse(msg.payload, 10, &info)); // truncated

    // Run 2: cup statistics (06), 21 fragments -> 315 payload bytes.
    cera_reassembler_init(&r);
    for (size_t i = 0; i < sizeof FRAG_STATS / sizeof FRAG_STATS[0]; i++) {
        cera_reassembly_result_t res = feed_hex(&r, FRAG_STATS[i], &msg);
        if (i + 1 < sizeof FRAG_STATS / sizeof FRAG_STATS[0]) {
            assert(res == CERA_REASSEMBLY_INCOMPLETE);
        } else {
            assert(res == CERA_REASSEMBLY_COMPLETE);
        }
    }
    assert(msg.cmd == CERA_CMD_STATS && msg.payload_len == 315);
    assert(msg.payload[0] == 0x01 && msg.payload[1] == 0x39); // header
    assert(msg.payload[2] == 0x01); // cups today
    printf("reassembly: info 29B + stats 315B ok\n");

    // Single frame passes through, even mid-fragment-sequence.
    cera_reassembler_init(&r);
    assert(feed_hex(&r, FRAG_STATS[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    assert(feed_hex(&r, "7e000bea00013c03210000", &msg) == CERA_REASSEMBLY_COMPLETE);
    assert(msg.cmd == CERA_CMD_STATUS && msg.payload_len == 6);
    for (size_t i = 1; i < sizeof FRAG_STATS / sizeof FRAG_STATS[0]; i++) {
        cera_reassembly_result_t res = feed_hex(&r, FRAG_STATS[i], &msg);
        assert(res == (i + 1 < sizeof FRAG_STATS / sizeof FRAG_STATS[0]
                           ? CERA_REASSEMBLY_INCOMPLETE
                           : CERA_REASSEMBLY_COMPLETE));
    }
    assert(msg.cmd == CERA_CMD_STATS && msg.payload_len == 315);

    // Orphan middle/last fragments: error, and state stays reset.
    cera_reassembler_init(&r);
    assert(feed_hex(&r, FRAG_STATS[1], &msg) == CERA_REASSEMBLY_ERROR);
    assert(feed_hex(&r, FRAG_INFO[1], &msg) == CERA_REASSEMBLY_ERROR);
    assert(!r.active);

    // Cmd mismatch mid-sequence: error + reset, then a clean run works.
    cera_reassembler_init(&r);
    assert(feed_hex(&r, FRAG_STATS[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    assert(feed_hex(&r, FRAG_INFO[1], &msg) == CERA_REASSEMBLY_ERROR);
    assert(!r.active && r.payload_len == 0);
    assert(feed_hex(&r, FRAG_INFO[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    assert(feed_hex(&r, FRAG_INFO[1], &msg) == CERA_REASSEMBLY_COMPLETE);
    assert(msg.cmd == CERA_CMD_INFO);

    // Corrupted fragment (bad checksum): error + reset.
    cera_reassembler_init(&r);
    assert(feed_hex(&r, FRAG_STATS[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    uint8_t raw[64];
    size_t len = hex_to_bytes(FRAG_STATS[1], raw, sizeof raw);
    raw[10] ^= 0xFF;
    assert(cera_reassembler_feed(&r, raw, len, &msg) == CERA_REASSEMBLY_ERROR);
    assert(!r.active);

    // Unknown flags: error + reset.
    uint8_t payload[2] = {0x01, 0x02};
    len = cera_frame_encode_ex(CERA_DIR_FROM_MACHINE, CERA_FLAG_SINGLE,
                               CERA_CMD_STATS, payload, sizeof payload,
                               raw, sizeof raw);
    assert(len > 0);
    raw[1] = 0x20; // not a defined flag value
    raw[3] = cera_checksum(raw, len);
    assert(cera_reassembler_feed(&r, raw, len, &msg) == CERA_REASSEMBLY_ERROR);

    // A new first fragment restarts, discarding the partial reply.
    cera_reassembler_init(&r);
    assert(feed_hex(&r, FRAG_STATS[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    assert(feed_hex(&r, FRAG_INFO[0], &msg) == CERA_REASSEMBLY_INCOMPLETE);
    assert(feed_hex(&r, FRAG_INFO[1], &msg) == CERA_REASSEMBLY_COMPLETE);
    assert(msg.cmd == CERA_CMD_INFO && msg.payload_len == 29);
    printf("reassembly errors/passthrough/restart ok\n");
}

int main(void)
{
    test_tx_encode();
    test_decode_rejects();
    test_heartbeat();
    test_settings();
    test_temperature_and_extraction();
    test_brew_and_clock();
    test_reassembly();
    printf("PASS\n");
    return 0;
}

// Host tests for probe_data (CERA58 read-only probe data model).
#include "probe_data.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static probe_result_t r;

int main(void)
{
    probe_result_init(&r, "PCM03S_58ZY", "AA:BB:CC:DD:EE:FF");
    assert(r.svc_count == 0 && r.notif_total == 0);

    assert(probe_add_svc(&r, "180A", 1, 9));
    assert(probe_add_svc(&r, "0000FFF0-0000-1000-8000-00805F9B34FB", 10, 20));
    assert(probe_add_chr(&r, "2A24", 2, 3, 0x02));          // read
    assert(probe_add_chr(&r, "FFF1", 11, 12, 0x10));        // notify
    assert(probe_add_chr(&r, "FFF2", 14, 15, 0x04 | 0x08)); // write
    assert(probe_add_dsc(&r, "2902", 13, 12));
    r.chr[1].cccd_handle = 13;
    r.chr[1].subscribed = true;
    r.chr[0].read_status = 1;
    memcpy(r.chr[0].read_val, "PCM03S", 6);
    r.chr[0].read_len = 6;
    r.discovery_done = true;

    assert(probe_chr_by_handle(&r, 12) == 1);
    assert(probe_chr_by_handle(&r, 99) == -1);

    // Formatting helpers
    char buf[64];
    const uint8_t d[] = { 0x01, 0xAB, 0x00, 0xFF };
    probe_hex(buf, sizeof(buf), d, sizeof(d));
    assert(strcmp(buf, "01 AB 00 FF") == 0);
    probe_hex(buf, 8, d, sizeof(d)); // must truncate safely
    assert(strlen(buf) < 8);
    probe_ascii(buf, sizeof(buf), (const uint8_t *)"A\x01" "B", 3);
    assert(strcmp(buf, "A.B") == 0);
    probe_props(buf, sizeof(buf), 0x02 | 0x10);
    assert(strcmp(buf, "r N") == 0);
    probe_props(buf, sizeof(buf), 0);
    assert(strcmp(buf, "-") == 0);
    probe_uuid_short(buf, sizeof(buf), "FFF1");
    assert(strcmp(buf, "FFF1") == 0);
    probe_uuid_short(buf, sizeof(buf),
                     "0000FFF0-0000-1000-8000-00805F9B34FB");
    assert(strcmp(buf, "0000FFF0..") == 0);

    // Table rendering contains the key facts
    static char lines[PROBE_MAX_LINES][PROBE_LINE_LEN];
    int n = probe_format_table(&r, lines, PROBE_MAX_LINES);
    assert(n > 6);
    bool saw_svc = false, saw_chr = false, saw_read = false, saw_dsc = false;
    for (int i = 0; i < n; i++) {
        if (strstr(lines[i], "S 180A")) saw_svc = true;
        if (strstr(lines[i], "C FFF1 h12 N sub")) saw_chr = true;
        if (strstr(lines[i], "PCM03S")) saw_read = true;
        if (strstr(lines[i], "D 2902 h13")) saw_dsc = true;
    }
    assert(saw_svc && saw_chr && saw_read && saw_dsc);

    // Notification ring: overflow keeps newest, chronological order
    for (int i = 0; i < PROBE_MAX_NOTIF + 5; i++) {
        uint8_t v = (uint8_t)i;
        probe_add_notif(&r, (uint32_t)(i * 100), 12, "FFF1", &v, 1);
    }
    assert(r.notif_total == PROBE_MAX_NOTIF + 5);
    assert(r.notif_count == PROBE_MAX_NOTIF);
    const probe_notif_t *first = probe_notif_at(&r, 0);
    const probe_notif_t *last = probe_notif_at(&r, PROBE_MAX_NOTIF - 1);
    assert(first && first->data[0] == 5);
    assert(last && last->data[0] == PROBE_MAX_NOTIF + 4);
    assert(probe_notif_at(&r, PROBE_MAX_NOTIF) == NULL);

    probe_format_notif(last, buf, sizeof(buf));
    assert(strstr(buf, "FFF1 1B") != NULL);

    // Caps
    probe_result_init(&r, "X", "Y");
    for (int i = 0; i < PROBE_MAX_CHR + 3; i++)
        probe_add_chr(&r, "FFF1", 1, 2, 0x10);
    assert(r.chr_count == PROBE_MAX_CHR && r.truncated);

    printf("test_probe_data: PASS\n");
    return 0;
}

#include "probe_data.h"

#include <stdio.h>
#include <string.h>

static void copy_str(char *dst, size_t cap, const char *src)
{
    if (!src) src = "";
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

void probe_result_init(probe_result_t *r, const char *name, const char *addr)
{
    memset(r, 0, sizeof(*r));
    copy_str(r->dev_name, sizeof(r->dev_name), name);
    copy_str(r->addr, sizeof(r->addr), addr);
}

bool probe_add_svc(probe_result_t *r, const char *uuid,
                   uint16_t start_handle, uint16_t end_handle)
{
    if (r->svc_count >= PROBE_MAX_SVC) { r->truncated = true; return false; }
    probe_svc_t *s = &r->svc[r->svc_count++];
    copy_str(s->uuid, sizeof(s->uuid), uuid);
    s->start_handle = start_handle;
    s->end_handle = end_handle;
    return true;
}

bool probe_add_chr(probe_result_t *r, const char *uuid, uint16_t def_handle,
                   uint16_t val_handle, uint8_t properties)
{
    if (r->chr_count >= PROBE_MAX_CHR) { r->truncated = true; return false; }
    probe_chr_t *c = &r->chr[r->chr_count++];
    memset(c, 0, sizeof(*c));
    copy_str(c->uuid, sizeof(c->uuid), uuid);
    c->def_handle = def_handle;
    c->val_handle = val_handle;
    c->properties = properties;
    return true;
}

bool probe_add_dsc(probe_result_t *r, const char *uuid, uint16_t handle,
                   uint16_t chr_val_handle)
{
    if (r->dsc_count >= PROBE_MAX_DSC) { r->truncated = true; return false; }
    probe_dsc_t *d = &r->dsc[r->dsc_count++];
    copy_str(d->uuid, sizeof(d->uuid), uuid);
    d->handle = handle;
    d->chr_val_handle = chr_val_handle;
    return true;
}

int probe_chr_by_handle(const probe_result_t *r, uint16_t val_handle)
{
    for (int i = 0; i < r->chr_count; i++)
        if (r->chr[i].val_handle == val_handle) return i;
    return -1;
}

void probe_add_notif(probe_result_t *r, uint32_t t_ms, uint16_t handle,
                     const char *uuid, const uint8_t *data, uint16_t len)
{
    probe_notif_t *n = &r->notif[r->notif_head];
    memset(n, 0, sizeof(*n));
    n->t_ms = t_ms;
    n->handle = handle;
    probe_uuid_short(n->uuid, sizeof(n->uuid), uuid ? uuid : "?");
    n->len = len > 255 ? 255 : (uint8_t)len;
    uint16_t keep = len < PROBE_NOTIF_DATA ? len : PROBE_NOTIF_DATA;
    if (data && keep) memcpy(n->data, data, keep);
    r->notif_head = (uint8_t)((r->notif_head + 1) % PROBE_MAX_NOTIF);
    if (r->notif_count < PROBE_MAX_NOTIF) r->notif_count++;
    r->notif_total++;
}

const probe_notif_t *probe_notif_at(const probe_result_t *r, int idx)
{
    if (idx < 0 || idx >= r->notif_count) return NULL;
    int start = (r->notif_head + PROBE_MAX_NOTIF - r->notif_count) %
                PROBE_MAX_NOTIF;
    return &r->notif[(start + idx) % PROBE_MAX_NOTIF];
}

void probe_hex(char *out, size_t cap, const uint8_t *data, size_t len)
{
    if (cap == 0) return;
    out[0] = '\0';
    size_t pos = 0;
    for (size_t i = 0; i < len; i++) {
        // Need 2 hex chars + separator + NUL; reserve room for "..".
        if (pos + 5 >= cap) {
            if (pos + 3 < cap) { memcpy(out + pos, "..", 3); }
            return;
        }
        int w = snprintf(out + pos, cap - pos, "%s%02X", i ? " " : "",
                         data[i]);
        if (w < 0) return;
        pos += (size_t)w;
    }
}

void probe_ascii(char *out, size_t cap, const uint8_t *data, size_t len)
{
    if (cap == 0) return;
    size_t n = len < cap - 1 ? len : cap - 1;
    for (size_t i = 0; i < n; i++)
        out[i] = (data[i] >= 0x20 && data[i] < 0x7F) ? (char)data[i] : '.';
    out[n] = '\0';
}

void probe_props(char *out, size_t cap, uint8_t p)
{
    // BLE GATT characteristic properties bits.
    static const struct { uint8_t bit; char ch; } map[] = {
        { 0x01, 'B' }, // broadcast
        { 0x02, 'r' }, // read
        { 0x04, 'w' }, // write without response
        { 0x08, 'W' }, // write
        { 0x10, 'N' }, // notify
        { 0x20, 'I' }, // indicate
        { 0x40, 'S' }, // authenticated signed writes
        { 0x80, 'X' }, // extended
    };
    if (cap == 0) return;
    size_t pos = 0;
    for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
        if (!(p & map[i].bit)) continue;
        if (pos + 2 >= cap) break;
        if (pos) out[pos++] = ' ';
        out[pos++] = map[i].ch;
    }
    if (pos == 0 && cap > 1) out[pos++] = '-';
    out[pos] = '\0';
}

void probe_uuid_short(char *out, size_t cap, const char *uuid)
{
    if (!uuid) uuid = "?";
    size_t n = strlen(uuid);
    if (n <= 8) { copy_str(out, cap, uuid); return; }
    // 128-bit: keep first group, e.g. "0000FFF0.."
    char tmp[12];
    size_t keep = n < 8 ? n : 8;
    memcpy(tmp, uuid, keep);
    tmp[keep] = '\0';
    snprintf(out, cap, "%s..", tmp);
}

static int add_line(char lines[][PROBE_LINE_LEN], int max, int idx,
                    const char *text)
{
    if (idx >= max) return idx;
    copy_str(lines[idx], PROBE_LINE_LEN, text);
    return idx + 1;
}

int probe_format_table(const probe_result_t *r, char lines[][PROBE_LINE_LEN],
                       int max_lines)
{
    char buf[PROBE_LINE_LEN + 32];
    int idx = 0;
    snprintf(buf, sizeof(buf), "%s %s", r->dev_name, r->addr);
    idx = add_line(lines, max_lines, idx, buf);
    snprintf(buf, sizeof(buf), "SVC %u CHR %u DSC %u%s",
             r->svc_count, r->chr_count, r->dsc_count,
             r->truncated ? " (trunc)" : "");
    idx = add_line(lines, max_lines, idx, buf);

    for (int i = 0; i < r->svc_count; i++) {
        const probe_svc_t *s = &r->svc[i];
        char su[16];
        probe_uuid_short(su, sizeof(su), s->uuid);
        snprintf(buf, sizeof(buf), "S %s h%u-%u", su,
                 s->start_handle, s->end_handle);
        idx = add_line(lines, max_lines, idx, buf);
        if (strlen(s->uuid) > 8) { // full 128-bit on its own line
            snprintf(buf, sizeof(buf), "  %s", s->uuid);
            idx = add_line(lines, max_lines, idx, buf);
        }
        for (int j = 0; j < r->chr_count; j++) {
            const probe_chr_t *c = &r->chr[j];
            if (c->val_handle < s->start_handle ||
                c->val_handle > s->end_handle)
                continue;
            char cu[16], props[24];
            probe_uuid_short(cu, sizeof(cu), c->uuid);
            probe_props(props, sizeof(props), c->properties);
            snprintf(buf, sizeof(buf), " C %s h%u %s%s", cu, c->val_handle,
                     props, c->subscribed ? " sub" : "");
            idx = add_line(lines, max_lines, idx, buf);
            if (strlen(c->uuid) > 8) {
                snprintf(buf, sizeof(buf), "   %s", c->uuid);
                idx = add_line(lines, max_lines, idx, buf);
            }
            if (c->read_status == 1) {
                char hex[40], asc[28];
                probe_hex(hex, sizeof(hex), c->read_val, c->read_len);
                probe_ascii(asc, sizeof(asc), c->read_val, c->read_len);
                snprintf(buf, sizeof(buf), "   = %s", hex);
                idx = add_line(lines, max_lines, idx, buf);
                snprintf(buf, sizeof(buf), "   \"%s\"", asc);
                idx = add_line(lines, max_lines, idx, buf);
            } else if (c->read_status == -1) {
                idx = add_line(lines, max_lines, idx, "   = read FAIL");
            }
            for (int k = 0; k < r->dsc_count; k++) {
                const probe_dsc_t *d = &r->dsc[k];
                if (d->chr_val_handle != c->val_handle) continue;
                char du[16];
                probe_uuid_short(du, sizeof(du), d->uuid);
                snprintf(buf, sizeof(buf), "   D %s h%u", du, d->handle);
                idx = add_line(lines, max_lines, idx, buf);
            }
        }
    }
    if (!r->discovery_done)
        idx = add_line(lines, max_lines, idx, "...");
    return idx;
}

void probe_format_notif(const probe_notif_t *n, char *out, size_t cap)
{
    char hex[40];
    size_t keep = n->len < PROBE_NOTIF_DATA ? n->len : PROBE_NOTIF_DATA;
    probe_hex(hex, sizeof(hex), n->data, keep);
    snprintf(out, cap, "%lu.%lus %s %uB %s",
             (unsigned long)(n->t_ms / 1000),
             (unsigned long)((n->t_ms % 1000) / 100),
             n->uuid, n->len, hex);
}

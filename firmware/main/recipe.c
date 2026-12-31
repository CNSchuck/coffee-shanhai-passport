#include "recipe.h"
#include <string.h>

// Valid ranges (see recipe.h).
#define TEMP_MIN_C      80
#define TEMP_MAX_C      95 // CERA58 target-temperature limit
#define FLOW_MIN_TENTHS 5    // 0.5 mL/s
#define FLOW_MAX_TENTHS 50   // 5.0 mL/s
#define PREINF_MAX_S    30
#define PAUSE_MAX_S     30
#define EXTRACT_MIN_S   15
#define EXTRACT_MAX_S   60
#define TARGET_MIN_TENTHS 100 // 10.0 g
#define TARGET_MAX_TENTHS 800 // 80.0 g

static int16_t clamp16(int16_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void recipe_defaults(recipe_t out[RECIPE_COUNT])
{
    static const recipe_t presets[RECIPE_COUNT] = {
        // name        temp flow preinf pause extract target
        // extract defaults = target/flow estimate (18/20/23 s), so the
        // preset totals stay 27/27/35 s as before v4.5.
        { "轻快果酸",   92,  20,  6,     3,    18,     360 },
        { "经典意式",   92,  18,  5,     2,    20,     360 },
        { "甜感浓缩",   90,  15,  8,     4,    23,     340 },
    };
    if (!out) return;
    memcpy(out, presets, sizeof(presets));
}

void recipe_clamp(recipe_t *r)
{
    if (!r) return;
    r->name[RECIPE_NAME_MAX - 1] = '\0';
    r->temp_c = clamp16(r->temp_c, TEMP_MIN_C, TEMP_MAX_C);
    r->flow_ml_s_tenths = clamp16(r->flow_ml_s_tenths,
                                  FLOW_MIN_TENTHS, FLOW_MAX_TENTHS);
    r->preinf_s = clamp16(r->preinf_s, 0, PREINF_MAX_S);
    r->pause_s = clamp16(r->pause_s, 0, PAUSE_MAX_S);
    r->extract_s = clamp16(r->extract_s, EXTRACT_MIN_S, EXTRACT_MAX_S);
    r->target_tenths = clamp16(r->target_tenths,
                               TARGET_MIN_TENTHS, TARGET_MAX_TENTHS);
}

int recipe_flow_level(const recipe_t *r)
{
    if (!r) return 8;
    // level = round(flow_ml_s * 4) = round(tenths * 2 / 5)
    int level = ((int)r->flow_ml_s_tenths * 2 + 2) / 5;
    if (level < 1) level = 1;
    if (level > 15) level = 15;
    return level;
}

uint32_t recipe_est_total_s(const recipe_t *r)
{
    if (!r) return 0;
    recipe_t c = *r;
    recipe_clamp(&c);
    return (uint32_t)c.preinf_s + (uint32_t)c.pause_s +
           (uint32_t)c.extract_s;
}

void history_init(history_t *h)
{
    if (!h) return;
    memset(h, 0, sizeof(*h));
}

void history_push(history_t *h, const history_entry_t *entry)
{
    if (!h || !entry) return;
    uint8_t keep = h->count < HISTORY_MAX ? h->count : HISTORY_MAX - 1;
    if (keep > 0) {
        memmove(&h->e[1], &h->e[0], (size_t)keep * sizeof(h->e[0]));
    }
    h->e[0] = *entry;
    h->count = (uint8_t)(keep + 1);
}

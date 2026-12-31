// Coffee recipes and brew history for the CERA58 ORBI-style make flow (v3).
// Pure logic, no ESP-IDF/LVGL dependency, host-testable.
// Temperatures in whole degrees C, flow in tenths of mL/s,
// weights in tenths of a gram, durations in seconds / ms as named.
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RECIPE_COUNT 3
#define RECIPE_NAME_MAX 24

typedef struct {
    char name[RECIPE_NAME_MAX];
    int16_t temp_c;            // 80..95 (CERA58 target limit)
    int16_t flow_ml_s_tenths;  // 流量 0.5..5.0 mL/s, tenths
    int16_t preinf_s;          // 预浸 0..30 s
    int16_t pause_s;           // 预浸后暂停 0..30 s
    int16_t extract_s;         // 萃取时间 15..60 s (萃取阶段, 不含预浸/暂停)
    int16_t target_tenths;     // 目标液重 10.0..80.0 g, tenths
} recipe_t;

// Fill out[] with the RECIPE_COUNT built-in presets.
void recipe_defaults(recipe_t out[RECIPE_COUNT]);

// Clamp every field into its valid range (and NUL-terminate the name).
void recipe_clamp(recipe_t *r);

// Map recipe flow (mL/s) to the machine flow slider step 1..15.
// The slider has no published mL/s scale; v4 uses level ~= flow * 4
// (2.0 mL/s -> 8, the vendor default; 1.5 -> 6), clamped to 1..15.
// Needs on-device calibration (see README).
int recipe_flow_level(const recipe_t *r);

// Total make time in seconds, heating excluded:
// preinf_s + pause_s + extract_s.
uint32_t recipe_est_total_s(const recipe_t *r);

// ---- History of finished makes, newest first (e[0] is the latest). ----
#define HISTORY_MAX 8
#define HISTORY_CURVE_PTS 60

typedef struct {
    char name[RECIPE_NAME_MAX];
    int16_t temp_c;
    int32_t target_tenths, final_tenths;
    uint32_t total_ms, preinf_ms, extract_ms;
    uint16_t curve_count;
    int16_t curve_w[HISTORY_CURVE_PTS]; // weight, tenths of a gram
    uint8_t curve_f[HISTORY_CURVE_PTS]; // flow, tenths of g/s, capped 255
} history_entry_t;

typedef struct {
    uint8_t count;
    history_entry_t e[HISTORY_MAX]; // e[0] newest
} history_t;

void history_init(history_t *h);

// Insert entry as the newest; entries beyond HISTORY_MAX drop off.
void history_push(history_t *h, const history_entry_t *entry);

#ifdef __cplusplus
}
#endif

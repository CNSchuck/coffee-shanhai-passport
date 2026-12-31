// ORBI-style make flow for the CERA58 + Timemore DOT (v4.1):
//   PREP (place cup, auto-tare) -> HEATING -> PREINF -> PAUSE ->
//   EXTRACT (curve sampled, auto-end at target weight) -> DONE.
// HEATING is either simulated (MAKE_HEAT_SIM_MS, no machine connected)
// or held (make_begin_ex hold=true): the caller watches the real water
// temperature. With auto-extract enabled (default), reaching target
// temperature arms a countdown (make_arm_auto_extract, 0-10 s,
// default 3 s, 0 = extract immediately); expiry
// advances to PREINF and returns MAKE_ACT_AUTO_EXTRACT so the caller
// sends the machine brew command. Any key cancels the countdown back
// to waiting for OK. With it disabled, only make_skip_heating() (user
// OK) advances. Auto-extract only arms inside a user-started make
// with the cup placed and tared.
// Pure logic, no ESP-IDF/LVGL dependency, host-testable.
// All weights in tenths of a gram, flow in tenths of g/s, time in ms.
// Phase timing is driven by the now_ms passed to make_update(), so the
// caller must call it regularly (e.g. every scale frame / 20 ms tick)
// even when the weight is not changing.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "brew_logic.h" // brew_curve_t
#include "recipe.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MAKE_IDLE = 0,
    MAKE_PREP,     // waiting for the cup; auto-tare once it settles
    MAKE_HEATING,  // simulated heating (or real, once cera_control lands)
    MAKE_PREINF,   // pre-infusion countdown
    MAKE_PAUSE,    // pause after pre-infusion
    MAKE_EXTRACT,  // extraction until target weight / manual stop
    MAKE_DONE,
} make_phase_t;

// Actions the caller should perform.
enum {
    MAKE_ACT_NONE         = 0,
    MAKE_ACT_TARE         = 1 << 0, // tare the scale (cup detected in PREP)
    MAKE_ACT_BEEP         = 1 << 1, // make finished
    MAKE_ACT_SAVE_HISTORY = 1 << 2, // persist make_to_history() entry
    MAKE_ACT_TARGET       = 1 << 3, // finished by reaching target weight
    MAKE_ACT_AUTO_EXTRACT = 1 << 4, // countdown expired: start brew now
    MAKE_ACT_TIME         = 1 << 5, // finished by extract-time limit
};

#define MAKE_HEAT_SIM_MS 8000 // simulated heating when no real water temp
#define MAKE_AUTO_EXTRACT_MS 3000 // 默认到温自动萃取倒计时
#define MAKE_AUTO_COUNTDOWN_MAX_S 10
#define MAKE_EARLY_STOP_MAX_TENTHS 50 // 提前停机量上限 5.0 g

typedef struct {
    recipe_t recipe;          // clamped copy of the chosen recipe
    make_phase_t phase;
    brew_curve_t curve;       // extraction curve, 2 points/second
    bool target_reached;      // finished by target liquid weight
    bool time_reached;        // finished by recipe extract_s limit
    int32_t final_tenths;     // final liquid weight (peak vs last, larger)
    uint32_t total_ms;        // pre-infusion start -> finish
    uint32_t preinf_ms;       // pre-infusion + pause, actual duration
    uint32_t extract_ms;      // extraction duration

    bool cup_tared;           // PREP auto-tare already fired for this cup
    bool use_weight;          // scale present at start; false = time-only stop
    bool heating_hold;        // real heating: HEATING waits for user confirm
    // User settings (persist across makes; caller loads/saves NVS).
    bool auto_extract_enabled; // default true (make_init)
    int32_t auto_countdown_s;  // 0..10, default 3; 0 = immediate
    int32_t early_stop_tenths; // stop this much before target, 0..50
    bool auto_countdown_active;
    uint32_t auto_deadline_ms;
    int32_t peak_tenths;      // peak weight during extraction
    int32_t last_weight_tenths;
    uint32_t phase_start_ms;  // scheduled start of the current phase
    uint32_t brew_start_ms;   // pre-infusion start (total/elapsed origin)
    uint32_t extract_start_ms;
    bool brew_started;
    bool extract_started;
    uint32_t last_sample_elapsed; // extraction elapsed at last curve sample

    // PREP cup-settle tracking.
    uint32_t stable_since_ms;
    int32_t stable_ref_tenths;
    bool stable_active;
} make_state_t;

void make_init(make_state_t *s);

// Enter PREP with recipe r (copied and clamped); resets run state.
void make_start_prep(make_state_t *s, const recipe_t *r, uint32_t now_ms);

// PREP -> HEATING. No-op outside PREP. Returns MAKE_ACT_* bitmask.
uint32_t make_begin(make_state_t *s, uint32_t now_ms);

// Like make_begin, but hold=true keeps HEATING until make_skip_heating()
// (real machine heating; no timed auto-advance into extraction).
uint32_t make_begin_ex(make_state_t *s, uint32_t now_ms, bool hold);

// HEATING -> PREINF immediately (user confirms extraction start).
// No-op outside HEATING. Returns MAKE_ACT_* bitmask.
uint32_t make_skip_heating(make_state_t *s, uint32_t now_ms);

// Settings (clamped). Survive make_start_prep; make_init defaults:
// auto-extract on, early stop 0.
void make_set_auto_extract(make_state_t *s, bool enabled);
// Latch whether a scale is present for this make (call after
// make_start_prep). false: no target-weight stop, extract-time only,
// weight readings ignored. Default true (make_init / make_start_prep).
void make_set_use_weight(make_state_t *s, bool use_weight);
void make_set_auto_countdown_s(make_state_t *s, int32_t seconds);
void make_set_early_stop_tenths(make_state_t *s, int32_t tenths);

// Mark the cup placed + tared (manual tare in PREP), so auto-extract
// may arm later. No-op outside PREP.
void make_mark_cup_ready(make_state_t *s);

// Arm the auto-extract countdown (auto_countdown_s). Only in held HEATING with the
// setting on and the cup tared; returns false otherwise (caller then
// waits for OK as in v4). Expiry is reported by make_update().
bool make_arm_auto_extract(make_state_t *s, uint32_t now_ms);

// Cancel a running countdown (any key / disconnect / cup removed);
// back to waiting for OK. Returns true if one was active.
bool make_cancel_auto_extract(make_state_t *s);

// Ms left in the auto-extract countdown; 0 when not active.
uint32_t make_auto_extract_remaining_ms(const make_state_t *s,
                                        uint32_t now_ms);

// Feed latest scale reading + clock. Drives cup tare, timed phase
// transitions, curve sampling and target-weight auto-end.
// Returns MAKE_ACT_* bitmask.
uint32_t make_update(make_state_t *s, int32_t weight_tenths,
                     int32_t flow_tenths, uint32_t now_ms);

// Manual stop. PREINF/PAUSE/EXTRACT -> DONE (SAVE_HISTORY only from
// EXTRACT, target_reached=false); PREP/HEATING -> IDLE.
// Returns MAKE_ACT_* bitmask.
uint32_t make_stop(make_state_t *s, uint32_t now_ms);

// Ms left in HEATING/PREINF/PAUSE; 0 in every other phase.
uint32_t make_phase_remaining_ms(const make_state_t *s, uint32_t now_ms);

// Ms since pre-infusion began (0 before, frozen at total_ms in DONE).
uint32_t make_elapsed_ms(const make_state_t *s, uint32_t now_ms);

// Ms since extraction began (0 before, frozen at extract_ms in DONE).
uint32_t make_extract_elapsed_ms(const make_state_t *s, uint32_t now_ms);

// Snapshot the finished make as a history entry; the extraction curve
// is down-sampled to at most HISTORY_CURVE_PTS points (first and last
// points preserved).
void make_to_history(const make_state_t *s, history_entry_t *out);

#ifdef __cplusplus
}
#endif

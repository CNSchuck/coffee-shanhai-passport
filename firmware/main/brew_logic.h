// Brew-mode state machine for the Timemore DOT display (v2).
// Pure logic, no ESP-IDF/LVGL dependency, host-testable.
// All weights in tenths of a gram, flow in tenths of g/s, time in ms.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BREW_MODE_BASIC = 0,   // 基本
    BREW_MODE_ESPRESSO,    // 意式
    BREW_MODE_POUROVER,    // 手冲
    BREW_MODE_COUNT,
} brew_mode_t;

typedef enum {
    BREW_PHASE_SETUP = 0,  // 手冲:称粉 / 意式:等放杯 / 基本:空闲
    BREW_PHASE_ARMED,      // 手冲:等注水 / 意式:已去皮等首滴
    BREW_PHASE_RUNNING,
    BREW_PHASE_PAUSED,
    BREW_PHASE_DONE,
} brew_phase_t;

// Actions the caller should perform on the scale.
enum {
    BREW_ACT_NONE        = 0,
    BREW_ACT_TARE        = 1 << 0,
    BREW_ACT_TIMER_START = 1 << 1,
    BREW_ACT_TIMER_PAUSE = 1 << 2,
    BREW_ACT_TIMER_RESET = 1 << 3,
    BREW_ACT_TARE_EMPTY  = 1 << 4, // v5.30: clear-negative empty scale
};

// Curve sampling: 2 points/second, up to 3 minutes.
#define BREW_CURVE_MAX 360
#define BREW_SAMPLE_MS 500

typedef struct {
    int16_t weight_tenths[BREW_CURVE_MAX];
    uint8_t flow_tenths[BREW_CURVE_MAX]; // capped at 255 (25.5 g/s)
    uint16_t count;
    uint32_t duration_ms;
    int32_t final_weight_tenths;
    int32_t dose_tenths;      // pour-over only, 0 if unknown
    brew_mode_t mode;
    bool valid;
} brew_curve_t;

typedef struct {
    brew_mode_t mode;
    brew_phase_t phase;

    int32_t dose_tenths;          // recorded coffee dose (pour-over)
    bool pour_vessel_tared;       // v5.35 pour step1: vessel tared, weigh dose
    int32_t peak_tenths;          // peak weight during running
    uint32_t elapsed_ms;          // accumulated brew time (excl. pauses)
    uint32_t run_start_ms;        // now_ms when current running segment began
    uint32_t last_sample_elapsed; // elapsed at last curve sample

    brew_curve_t curve;           // current / just-finished brew
    brew_curve_t last_done;       // previous completed brew, for review

    // Trigger tracking
    int32_t prev_weight_tenths;
    uint32_t above_since_ms;      // weight above start threshold since
    uint32_t stable_since_ms;     // weight stable (cup detection) since
    int32_t stable_ref_tenths;
    uint32_t low_flow_since_ms;   // flow near zero since (espresso auto-end)
    bool tare_pending;            // waiting for weight to settle near 0 after tare
    bool cup_zero_locked;         // v5.26: cup auto-zero fired once; locked
                                  // until cup removed (w <= -20 g) re-arms
    uint32_t stop_delay_ms;       // espresso: low-flow time before auto-end
    int32_t target_tenths;        // v5.29: target weight, 0 = off; reaching
                                  // it pauses the timer (reading stays live)
    bool target_paused;           // target pause already fired this run
    // v5.29 first-drip baseline: after tare the scale must settle to a
    // stable baseline before any weight rise counts as dripping, so
    // cup placement / tare settling never starts the timer by itself.
    int32_t baseline_tenths;
    uint32_t baseline_since_ms;
    bool baseline_ready;
    // v5.30: scale connected/entered with a clear negative reading
    // (cup was tared then taken away, e.g. -56.3 g). SETUP tracks the
    // negative floor: a stable clear-negative auto-zeroes the empty
    // scale and re-arms; a cup placed before that (rise >= 30 g from
    // the floor, ending near zero) is still detected as a cup.
    int32_t setup_min_tenths;
    uint32_t neg_since_ms;
    int32_t neg_ref_tenths;
    bool neg_zero_pending;        // empty tare sent, awaiting ~0
    uint32_t neg_zero_sent_ms;
} brew_state_t;

void brew_init(brew_state_t *s);
void brew_set_mode(brew_state_t *s, brew_mode_t mode);

// Espresso auto-end delay: flow must stay near zero this long before
// the brew finishes (v5 功能设置「意式停止延时」, default 8 s in UI;
// brew_init default 2 s keeps the v4 behaviour). Clamped 0..30 s;
// 0 finishes on the first low-flow frame after the minimum run.
void brew_set_stop_delay_ms(brew_state_t *s, uint32_t delay_ms);

// v5.29: target weight (tenths of g, 0 = off) for espresso/pour-over
// standalone scale modes. Reaching it while running pauses the timer
// once per run; weight/flow readings keep updating live.
void brew_set_target_tenths(brew_state_t *s, int32_t target_tenths);

// Feed latest scale reading. Returns BREW_ACT_* bitmask.
uint32_t brew_update(brew_state_t *s, int32_t weight_tenths,
                     int32_t flow_tenths, uint32_t now_ms);

// Key intents from the UI layer.
typedef enum {
    BREW_KEY_PRIMARY,  // OK click: context action
    BREW_KEY_UP,       // UP click: timer / manual start-pause
    BREW_KEY_DOWN,     // DOWN click: reset
} brew_key_t;

uint32_t brew_key(brew_state_t *s, brew_key_t key,
                  int32_t weight_tenths, uint32_t now_ms);

// Long-press clear (v4.5): in PAUSED phase, clear the timer and return
// to SETUP (dose cleared in pour-over; last_done kept for review).
// No-op in other phases. Returns BREW_ACT_* bitmask.
uint32_t brew_clear_time(brew_state_t *s);

// Current elapsed brew time in ms (live while running).
uint32_t brew_elapsed_ms(const brew_state_t *s, uint32_t now_ms);

// Summary helpers (valid in DONE, harmless otherwise).
int32_t brew_ratio_tenths(const brew_state_t *s); // water/dose *10, 0 if n/a
int32_t brew_avg_flow_tenths(const brew_state_t *s);

#ifdef __cplusplus
}
#endif

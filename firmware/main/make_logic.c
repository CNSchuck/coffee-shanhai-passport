#include "make_logic.h"
#include <string.h>

// ---- PREP cup auto-tare thresholds (tenths of g, ms). Tune on device. ----
// Same fast-tare recipe as espresso cup detection in brew_logic.c: a cup
// (>= 30.0 g) settled within +-3.0 g for 200 ms triggers one tare. The
// wide band tolerates placement bounce; a still-rising load keeps
// resetting the timer. After taring, the cup being taken away shows as a
// large negative weight (< -20.0 g), which re-arms detection so the next
// cup can tare again. Only evaluated in PREP, never mid-make.
#define CUP_MIN_WEIGHT   300  // 30.0 g
#define CUP_STABLE_MS    200
#define CUP_STABLE_BAND  30   // +-3.0 g around first placement frame
#define CUP_REMOVED_BELOW (-200) // -20.0 g: tared cup was lifted off

static void reset_run(make_state_t *s)
{
    s->target_reached = false;
    s->time_reached = false;
    s->final_tenths = 0;
    s->total_ms = 0;
    s->preinf_ms = 0;
    s->extract_ms = 0;
    s->cup_tared = false;
    s->use_weight = true; // caller re-latches via make_set_use_weight
    s->heating_hold = false;
    s->auto_countdown_active = false;
    s->auto_deadline_ms = 0;
    // auto_extract_enabled / early_stop_tenths are user settings:
    // preserved across makes, defaulted in make_init only.
    s->peak_tenths = 0;
    s->last_weight_tenths = 0;
    s->phase_start_ms = 0;
    s->brew_start_ms = 0;
    s->extract_start_ms = 0;
    s->brew_started = false;
    s->extract_started = false;
    s->last_sample_elapsed = 0;
    s->stable_since_ms = 0;
    s->stable_ref_tenths = 0;
    s->stable_active = false;
    memset(&s->curve, 0, sizeof(s->curve));
    s->curve.mode = BREW_MODE_ESPRESSO;
}

void make_init(make_state_t *s)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
    recipe_t defaults[RECIPE_COUNT];
    recipe_defaults(defaults);
    s->recipe = defaults[0];
    s->phase = MAKE_IDLE;
    s->auto_extract_enabled = true; // default on (v4.1)
    s->auto_countdown_s = MAKE_AUTO_EXTRACT_MS / 1000;
    s->early_stop_tenths = 0;
    reset_run(s);
}

void make_start_prep(make_state_t *s, const recipe_t *r, uint32_t now_ms)
{
    if (!s || !r) return;
    s->recipe = *r;
    recipe_clamp(&s->recipe);
    reset_run(s);
    s->phase = MAKE_PREP;
    s->phase_start_ms = now_ms;
}

// Duration of a timed phase, or 0 for phases make_update does not advance.
static uint32_t phase_duration_ms(const make_state_t *s)
{
    switch (s->phase) {
    case MAKE_HEATING: return MAKE_HEAT_SIM_MS;
    case MAKE_PREINF:  return (uint32_t)s->recipe.preinf_s * 1000u;
    case MAKE_PAUSE:   return (uint32_t)s->recipe.pause_s * 1000u;
    default:           return 0;
    }
}

static void enter_preinf(make_state_t *s, uint32_t start_ms)
{
    s->phase = MAKE_PREINF;
    s->phase_start_ms = start_ms;
    s->brew_start_ms = start_ms;
    s->brew_started = true;
}

static void enter_extract(make_state_t *s, uint32_t start_ms)
{
    s->phase = MAKE_EXTRACT;
    s->phase_start_ms = start_ms;
    s->extract_start_ms = start_ms;
    s->extract_started = true;
    // Actual pre-infusion + pause time (scheduled starts, so a late
    // make_update call does not inflate it).
    s->preinf_ms = start_ms - s->brew_start_ms;
}

// Advance HEATING -> PREINF -> PAUSE -> EXTRACT while phases are due.
// Next phases start at their scheduled time (previous start + duration),
// not at now_ms, so timing stays exact even if updates arrive late or
// in one big jump. Zero-length preinf/pause are skipped through.
static void advance_timed(make_state_t *s, uint32_t now_ms)
{
    for (;;) {
        uint32_t dur;
        uint32_t next_start;
        switch (s->phase) {
        case MAKE_HEATING:
            if (s->heating_hold) return; // real heating: user confirms
            // fall through
        case MAKE_PREINF:
        case MAKE_PAUSE:
            dur = phase_duration_ms(s);
            if (now_ms - s->phase_start_ms < dur) return;
            next_start = s->phase_start_ms + dur;
            break;
        default:
            return;
        }
        if (s->phase == MAKE_HEATING) {
            enter_preinf(s, next_start);
        } else if (s->phase == MAKE_PREINF) {
            if (s->recipe.pause_s > 0) {
                s->phase = MAKE_PAUSE;
                s->phase_start_ms = next_start;
            } else {
                enter_extract(s, next_start);
            }
        } else { // MAKE_PAUSE
            enter_extract(s, next_start);
        }
    }
}

uint32_t make_begin_ex(make_state_t *s, uint32_t now_ms, bool hold)
{
    if (!s || s->phase != MAKE_PREP) return MAKE_ACT_NONE;
    s->phase = MAKE_HEATING;
    s->phase_start_ms = now_ms;
    s->stable_active = false;
    s->heating_hold = hold;
    return MAKE_ACT_NONE;
}

uint32_t make_begin(make_state_t *s, uint32_t now_ms)
{
    return make_begin_ex(s, now_ms, false);
}

uint32_t make_skip_heating(make_state_t *s, uint32_t now_ms)
{
    if (!s || s->phase != MAKE_HEATING) return MAKE_ACT_NONE;
    s->auto_countdown_active = false;
    enter_preinf(s, now_ms);
    advance_timed(s, now_ms); // skip through zero-length preinf/pause
    return MAKE_ACT_NONE;
}

void make_set_use_weight(make_state_t *s, bool use_weight)
{
    if (!s) return;
    s->use_weight = use_weight;
}

void make_set_auto_extract(make_state_t *s, bool enabled)
{
    if (!s) return;
    s->auto_extract_enabled = enabled;
    if (!enabled) s->auto_countdown_active = false;
}

void make_set_auto_countdown_s(make_state_t *s, int32_t seconds)
{
    if (!s) return;
    if (seconds < 0) seconds = 0;
    if (seconds > MAKE_AUTO_COUNTDOWN_MAX_S)
        seconds = MAKE_AUTO_COUNTDOWN_MAX_S;
    s->auto_countdown_s = seconds;
}

void make_set_early_stop_tenths(make_state_t *s, int32_t tenths)
{
    if (!s) return;
    if (tenths < 0) tenths = 0;
    if (tenths > MAKE_EARLY_STOP_MAX_TENTHS)
        tenths = MAKE_EARLY_STOP_MAX_TENTHS;
    s->early_stop_tenths = tenths;
}

void make_mark_cup_ready(make_state_t *s)
{
    if (!s || s->phase != MAKE_PREP) return;
    s->cup_tared = true;
    s->stable_active = false;
}

bool make_arm_auto_extract(make_state_t *s, uint32_t now_ms)
{
    if (!s || s->phase != MAKE_HEATING || !s->heating_hold ||
        !s->auto_extract_enabled || !s->cup_tared ||
        s->auto_countdown_active)
        return false;
    s->auto_countdown_active = true;
    s->auto_deadline_ms = now_ms + (uint32_t)s->auto_countdown_s * 1000;
    return true;
}

bool make_cancel_auto_extract(make_state_t *s)
{
    if (!s || !s->auto_countdown_active) return false;
    s->auto_countdown_active = false;
    return true;
}

uint32_t make_auto_extract_remaining_ms(const make_state_t *s,
                                        uint32_t now_ms)
{
    if (!s || !s->auto_countdown_active) return 0;
    // Signed diff: correct across uint32 ms wraparound.
    int32_t left = (int32_t)(s->auto_deadline_ms - now_ms);
    return left > 0 ? (uint32_t)left : 0;
}

// reason: 0 manual, 1 target weight, 2 extract-time limit.
static uint32_t finish(make_state_t *s, uint32_t now_ms, int reason)
{
    s->phase = MAKE_DONE;
    s->target_reached = reason == 1;
    s->time_reached = reason == 2;
    s->final_tenths = s->peak_tenths > s->last_weight_tenths
                          ? s->peak_tenths
                          : s->last_weight_tenths;
    if (s->brew_started) s->total_ms = now_ms - s->brew_start_ms;
    if (s->extract_started) {
        s->extract_ms = now_ms - s->extract_start_ms;
    } else if (s->brew_started) {
        // Stopped during pre-infusion/pause: all of it counts as preinf.
        s->preinf_ms = s->total_ms;
        s->extract_ms = 0;
    }
    s->curve.duration_ms = s->extract_ms;
    s->curve.final_weight_tenths = s->final_tenths;
    s->curve.valid = s->curve.count > 0;
    return MAKE_ACT_BEEP |
           (s->extract_started ? MAKE_ACT_SAVE_HISTORY : MAKE_ACT_NONE) |
           (reason == 1 ? MAKE_ACT_TARGET : MAKE_ACT_NONE) |
           (reason == 2 ? MAKE_ACT_TIME : MAKE_ACT_NONE);
}

static void sample(make_state_t *s, int32_t w, int32_t flow, uint32_t elapsed)
{
    if (s->curve.count >= BREW_CURVE_MAX) return;
    if (s->curve.count > 0 &&
        elapsed - s->last_sample_elapsed < BREW_SAMPLE_MS) return;
    s->last_sample_elapsed = elapsed;
    uint16_t i = s->curve.count++;
    if (w > 32767) w = 32767;
    if (w < -32768) w = -32768;
    s->curve.weight_tenths[i] = (int16_t)w;
    if (flow < 0) flow = 0;
    if (flow > 255) flow = 255;
    s->curve.flow_tenths[i] = (uint8_t)flow;
    s->curve.duration_ms = elapsed;
    s->curve.final_weight_tenths = s->peak_tenths;
    s->curve.valid = true;
}

static uint32_t update_prep(make_state_t *s, int32_t w, uint32_t now_ms)
{
    if (s->cup_tared) {
        if (w < CUP_REMOVED_BELOW) {
            s->cup_tared = false;
    s->heating_hold = false; // cup lifted off: re-arm for the next
            s->stable_active = false;
        }
        return MAKE_ACT_NONE;
    }
    if (w < CUP_MIN_WEIGHT) {
        s->stable_active = false;
        return MAKE_ACT_NONE;
    }
    if (!s->stable_active ||
        w - s->stable_ref_tenths > CUP_STABLE_BAND ||
        s->stable_ref_tenths - w > CUP_STABLE_BAND) {
        s->stable_active = true;
        s->stable_since_ms = now_ms;
        s->stable_ref_tenths = w;
        return MAKE_ACT_NONE;
    }
    if (now_ms - s->stable_since_ms >= CUP_STABLE_MS) {
        s->stable_active = false;
        s->cup_tared = true;
        return MAKE_ACT_TARE;
    }
    return MAKE_ACT_NONE;
}

uint32_t make_update(make_state_t *s, int32_t weight_tenths,
                     int32_t flow_tenths, uint32_t now_ms)
{
    if (!s) return MAKE_ACT_NONE;
    s->last_weight_tenths = s->use_weight ? weight_tenths : 0;

    // Auto-extract countdown expiry: start pre-infusion and tell the
    // caller to send the machine brew command. Cup lifted off during
    // the countdown (large negative weight) cancels instead.
    if (s->phase == MAKE_HEATING && s->auto_countdown_active) {
        if (s->use_weight && weight_tenths < CUP_REMOVED_BELOW) {
            s->auto_countdown_active = false;
            s->cup_tared = false;
        } else if ((int32_t)(now_ms - s->auto_deadline_ms) >= 0) {
            s->auto_countdown_active = false;
            enter_preinf(s, now_ms);
            advance_timed(s, now_ms);
            return MAKE_ACT_AUTO_EXTRACT;
        }
    }

    // v5.28: cup lifted off during heating/countdown clears
    // cup_tared; putting the (already zeroed) cup back shows near
    // zero. Re-confirm it without a second tare so auto-extract can
    // arm again instead of waiting forever.
    if (s->phase == MAKE_HEATING && !s->cup_tared && s->use_weight) {
        if (weight_tenths > -20 && weight_tenths < 20) {
            if (!s->stable_active) {
                s->stable_active = true;
                s->stable_since_ms = now_ms;
                s->stable_ref_tenths = weight_tenths;
            } else if (now_ms - s->stable_since_ms >= CUP_STABLE_MS) {
                s->stable_active = false;
                s->cup_tared = true;
            }
        } else {
            s->stable_active = false;
        }
    }

    // Timed phases advance on the clock alone, weight or no weight.
    advance_timed(s, now_ms);

    switch (s->phase) {
    case MAKE_PREP:
        return update_prep(s, weight_tenths, now_ms);
    case MAKE_EXTRACT: {
        // No scale: readings are stale/absent; ignore them entirely
        // and stop on extract time alone.
        if (!s->use_weight) { weight_tenths = 0; flow_tenths = 0; }
        if (weight_tenths > s->peak_tenths) s->peak_tenths = weight_tenths;
        sample(s, weight_tenths, flow_tenths,
               now_ms - s->extract_start_ms);
        // Dual auto-stop, whichever comes first: target liquid weight
        // (minus optional early-stop offset) or the recipe extract
        // time limit (extract_s seconds of EXTRACT phase). Weight is
        // checked first so a simultaneous hit reports as target.
        if (s->use_weight && weight_tenths >=
            s->recipe.target_tenths - s->early_stop_tenths) {
            return finish(s, now_ms, 1);
        }
        if (now_ms - s->extract_start_ms >=
            (uint32_t)s->recipe.extract_s * 1000u) {
            return finish(s, now_ms, 2);
        }
        return MAKE_ACT_NONE;
    }
    default:
        return MAKE_ACT_NONE;
    }
}

uint32_t make_stop(make_state_t *s, uint32_t now_ms)
{
    if (!s) return MAKE_ACT_NONE;
    s->auto_countdown_active = false;
    switch (s->phase) {
    case MAKE_PREP:
    case MAKE_HEATING:
        s->phase = MAKE_IDLE;
        s->stable_active = false;
        return MAKE_ACT_NONE;
    case MAKE_PREINF:
    case MAKE_PAUSE:
    case MAKE_EXTRACT:
        // finish() adds SAVE_HISTORY only if extraction had started.
        return finish(s, now_ms, 0);
    default: // IDLE / DONE
        return MAKE_ACT_NONE;
    }
}

uint32_t make_phase_remaining_ms(const make_state_t *s, uint32_t now_ms)
{
    if (!s) return 0;
    if (s->phase == MAKE_HEATING && s->heating_hold) return 0;
    uint32_t dur = phase_duration_ms(s);
    if (dur == 0) return 0;
    uint32_t elapsed = now_ms - s->phase_start_ms;
    return elapsed >= dur ? 0 : dur - elapsed;
}

uint32_t make_elapsed_ms(const make_state_t *s, uint32_t now_ms)
{
    if (!s || !s->brew_started) return 0;
    if (s->phase == MAKE_DONE) return s->total_ms;
    return now_ms - s->brew_start_ms;
}

uint32_t make_extract_elapsed_ms(const make_state_t *s, uint32_t now_ms)
{
    if (!s || !s->extract_started) return 0;
    if (s->phase == MAKE_DONE) return s->extract_ms;
    return now_ms - s->extract_start_ms;
}

void make_to_history(const make_state_t *s, history_entry_t *out)
{
    if (!s || !out) return;
    memset(out, 0, sizeof(*out));
    memcpy(out->name, s->recipe.name, sizeof(out->name));
    out->name[RECIPE_NAME_MAX - 1] = '\0';
    out->temp_c = s->recipe.temp_c;
    out->target_tenths = s->recipe.target_tenths;
    out->final_tenths = s->final_tenths;
    out->total_ms = s->total_ms;
    out->preinf_ms = s->preinf_ms;
    out->extract_ms = s->extract_ms;

    uint16_t n = s->curve.count;
    if (n == 0) return;
    uint16_t m = n <= HISTORY_CURVE_PTS ? n : HISTORY_CURVE_PTS;
    out->curve_count = m;
    for (uint16_t i = 0; i < m; i++) {
        // Evenly spaced source index; i=0 -> first, i=m-1 -> last point.
        uint16_t src = m == 1 ? 0
                              : (uint16_t)(((uint32_t)i * (n - 1)) / (m - 1));
        out->curve_w[i] = s->curve.weight_tenths[src];
        out->curve_f[i] = s->curve.flow_tenths[src];
    }
}

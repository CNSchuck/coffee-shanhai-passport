#include "brew_logic.h"
#include <string.h>

// ---- Auto-trigger thresholds (tenths of g / g/s, ms). Tune on device. ----
// Pour-over: water weight above this, sustained, starts the timer.
#define POUR_START_WEIGHT   10    // 1.0 g (v5.30: more sensitive)
#define POUR_START_HOLD_MS  200
// Pour-over finish: server removed -> weight collapses far below peak.
#define POUR_DROP_TENTHS    400   // 40.0 g below peak
// Espresso fast cup tare: cup placed = weight jump above this, then only
// briefly settled. The scale pushes a frame every 100 ms, so 200 ms means
// the placement frame plus two confirming frames -> tare is sent roughly
// 0.2-0.3 s after the cup lands (plus one frame of scale-side settling).
// The wide band tolerates the bounce/overshoot of a cup being set down
// without restarting the timer; a still-rising load (hand pressing down,
// weight climbing frame to frame) keeps resetting it. Only evaluated in
// SETUP phase, so it can never tare mid-extraction. Light touches below
// CUP_MIN_WEIGHT never trigger.
#define CUP_MIN_WEIGHT      300   // 30.0 g (small espresso cups are ~50 g+)
#define CUP_STABLE_MS       200
#define CUP_STABLE_BAND     30    // +-3.0 g around first placement frame
// Espresso first drip (v5.29): weight rising this far above the
// settled post-tare baseline, sustained. Flow alone never starts:
// cup placement and tare settling spike the flow reading, which made
// the timer start right after cup auto-zero on the real device.
#define DRIP_WEIGHT         3     // 0.3 g above baseline (v5.30)
#define DRIP_HOLD_MS        200
// Baseline settle: weight within this band, flow near zero, this long.
#define BASELINE_BAND       3     // +-0.3 g
#define BASELINE_FLOW       2     // 0.2 g/s
#define BASELINE_SETTLE_MS  300
// A sudden single-frame jump this far is an object being placed,
// not dripping: re-baseline at the new load instead of starting.
#define LOAD_JUMP_TENTHS    50    // 5.0 g
// v5.30 clear-negative empty scale: stable this long in SETUP ->
// auto-zero to 0 and re-arm (connecting at -56.3 g must not leave
// the first cup ending near zero, below cup detection).
#define NEG_EMPTY_BELOW     (-200) // -20.0 g
#define NEG_EMPTY_STABLE_MS 500
#define NEG_ZERO_TIMEOUT_MS 3000
// Espresso auto-end: flow at/below this for this long (after min time).
#define ESP_END_FLOW        1     // 0.1 g/s
#define ESP_END_HOLD_MS     2000
#define ESP_MIN_RUN_MS      8000
#define ESP_MIN_WEIGHT      50    // 5.0 g
// Cup removed during extraction.
#define ESP_DROP_TENTHS     150   // 15.0 g below peak

static void reset_run(brew_state_t *s)
{
    s->peak_tenths = 0;
    s->elapsed_ms = 0;
    s->last_sample_elapsed = 0;
    s->above_since_ms = 0;
    s->stable_since_ms = 0;
    s->low_flow_since_ms = 0;
    s->tare_pending = false;
    s->target_paused = false;
    s->baseline_tenths = 0;
    s->baseline_since_ms = 0;
    s->baseline_ready = false;
    s->setup_min_tenths = 0;
    s->neg_since_ms = 0;
    s->neg_ref_tenths = 0;
    s->neg_zero_pending = false;
    s->neg_zero_sent_ms = 0;
    memset(&s->curve, 0, sizeof(s->curve));
    s->curve.mode = s->mode;
}

void brew_set_stop_delay_ms(brew_state_t *s, uint32_t delay_ms)
{
    if (delay_ms > 30000) delay_ms = 30000;
    s->stop_delay_ms = delay_ms;
}

void brew_set_target_tenths(brew_state_t *s, int32_t target_tenths)
{
    s->target_tenths = target_tenths > 0 ? target_tenths : 0;
}

void brew_init(brew_state_t *s)
{
    memset(s, 0, sizeof(*s));
    s->stop_delay_ms = ESP_END_HOLD_MS;
    s->mode = BREW_MODE_BASIC;
    s->phase = BREW_PHASE_SETUP;
    s->curve.mode = s->mode;
}

void brew_set_mode(brew_state_t *s, brew_mode_t mode)
{
    brew_curve_t keep = s->last_done;
    uint32_t stop_delay = s->stop_delay_ms;
    int32_t target = s->target_tenths;
    s->mode = mode;
    s->phase = BREW_PHASE_SETUP;
    s->dose_tenths = 0;
    s->pour_vessel_tared = false;
    s->cup_zero_locked = false; // mode switch starts a fresh cup cycle
    reset_run(s);
    s->last_done = keep;
    s->stop_delay_ms = stop_delay;
    s->target_tenths = target;
}

uint32_t brew_elapsed_ms(const brew_state_t *s, uint32_t now_ms)
{
    if (s->phase == BREW_PHASE_RUNNING) {
        return s->elapsed_ms + (now_ms - s->run_start_ms);
    }
    return s->elapsed_ms;
}

static void sample(brew_state_t *s, int32_t w, int32_t flow, uint32_t elapsed)
{
    if (s->curve.count >= BREW_CURVE_MAX) return;
    if (s->curve.count > 0 && elapsed - s->last_sample_elapsed < BREW_SAMPLE_MS) return;
    s->last_sample_elapsed = elapsed;
    uint16_t i = s->curve.count++;
    if (w > 32767) w = 32767;
    if (w < -32768) w = -32768;
    s->curve.weight_tenths[i] = (int16_t)w;
    if (flow < 0) flow = 0;
    if (flow > 255) flow = 255;
    s->curve.flow_tenths[i] = (uint8_t)flow;
    s->curve.duration_ms = elapsed;
}

static uint32_t start_running(brew_state_t *s, uint32_t now_ms)
{
    s->phase = BREW_PHASE_RUNNING;
    // v5.30: backfill the drip-detection hold: elapsed counts from
    // when the rise first crossed the threshold, not from when the
    // hold confirmed it, so the timer is not seconds late.
    s->run_start_ms = s->above_since_ms ? s->above_since_ms : now_ms;
    s->low_flow_since_ms = 0;
    return BREW_ACT_TIMER_START;
}

static uint32_t finish(brew_state_t *s, uint32_t now_ms)
{
    s->elapsed_ms = brew_elapsed_ms(s, now_ms);
    s->phase = BREW_PHASE_DONE;
    s->curve.duration_ms = s->elapsed_ms;
    s->curve.final_weight_tenths = s->peak_tenths;
    s->curve.dose_tenths = s->dose_tenths;
    s->curve.mode = s->mode;
    s->curve.valid = s->curve.count > 0;
    s->last_done = s->curve;
    return BREW_ACT_TIMER_PAUSE;
}

uint32_t brew_update(brew_state_t *s, int32_t w, int32_t flow, uint32_t now_ms)
{
    uint32_t act = BREW_ACT_NONE;
    int32_t prev = s->prev_weight_tenths;
    s->prev_weight_tenths = w;

    // v5.30: clear-negative reading in SETUP = tared cup already
    // taken away (connect/entry default -56.3 g). Stable negative
    // auto-zeroes the empty scale once and re-arms the cup cycle;
    // the first cup then lands at its real weight and cup detection
    // fires, instead of ending near zero and never arming. While
    // the empty tare is pending, cup detection is held so the
    // return to ~0 is not mistaken for a cup placement.
    // v5.32: pour-over has NO automatic zero at all (no cup
    // auto-zero, no negative empty zero): the user weighs the dose
    // first and confirms with OK, which records + tares. After the
    // target reminder the reading must never auto-zero.
    if (s->mode != BREW_MODE_POUROVER &&
        s->phase == BREW_PHASE_SETUP && !s->target_paused) {
        if (w < s->setup_min_tenths) s->setup_min_tenths = w;
        if (s->neg_zero_pending) {
            if (w > -20 && w < 20) {
                s->neg_zero_pending = false;
                s->setup_min_tenths = 0;
                s->neg_since_ms = 0;
            } else if (now_ms - s->neg_zero_sent_ms >=
                       NEG_ZERO_TIMEOUT_MS) {
                s->neg_zero_pending = false; // retry below if still neg
                s->neg_since_ms = 0;
            }
        } else if (w <= NEG_EMPTY_BELOW) {
            if (s->neg_since_ms == 0 ||
                w - s->neg_ref_tenths > BASELINE_BAND ||
                s->neg_ref_tenths - w > BASELINE_BAND) {
                s->neg_since_ms = now_ms;
                s->neg_ref_tenths = w;
            } else if (now_ms - s->neg_since_ms >=
                       NEG_EMPTY_STABLE_MS) {
                s->neg_since_ms = 0;
                s->neg_zero_pending = true;
                s->neg_zero_sent_ms = now_ms;
                s->setup_min_tenths = 0;
                s->cup_zero_locked = false;
                act |= BREW_ACT_TARE_EMPTY;
            }
        } else {
            s->neg_since_ms = 0;
        }
    }

    if (s->mode == BREW_MODE_BASIC) {
        // v5.41 audit: basic shows the same flow curve card as the
        // other scale modes, but never sampled, so it stayed flat
        // with peak 0. Sample while its timer runs (axis labels in
        // main.c already follow curve duration/peak).
        if (s->phase == BREW_PHASE_RUNNING) {
            if (w > s->peak_tenths) s->peak_tenths = w;
            sample(s, w, flow, brew_elapsed_ms(s, now_ms));
        }
        return act;
    }

    // v5.26 cup auto-zero lock: after it fires once, adding more items
    // on top must not tare again (real-device report). Re-arm only when
    // the cup is taken away -- weight drops clearly negative against
    // the tared cup -- after which an empty-scale re-zero + next cup
    // placement (>= CUP_MIN_WEIGHT) can auto-zero again. Near-zero
    // alone does NOT re-arm: that is the normal locked state (tared
    // cup sitting on the scale).
    // v5.30: after the target pause, a falling/negative reading
    // (cup lifted off, w=-454 in the log) must NOT re-arm or
    // auto-zero: the final reading stays until the user ends /
    // resets / switches mode. Only then does the next cup cycle
    // re-arm.
    if (s->mode == BREW_MODE_ESPRESSO && s->cup_zero_locked &&
        s->phase != BREW_PHASE_RUNNING &&
        !s->target_paused && w <= -200)
        s->cup_zero_locked = false;

    switch (s->phase) {
    case BREW_PHASE_SETUP:
        if (s->mode == BREW_MODE_ESPRESSO && s->cup_zero_locked) {
            // v5.28: cup already zeroed this cycle. Adding weight must
            // NOT tare again, and extraction must not wait for a
            // second zero: a settled near-zero (tared cup) or settled
            // load arms drip detection directly, no tare sent.
            if ((w > -20 && w < 20) || w >= CUP_MIN_WEIGHT) {
                if (s->stable_since_ms == 0 ||
                    w - s->stable_ref_tenths > CUP_STABLE_BAND ||
                    s->stable_ref_tenths - w > CUP_STABLE_BAND) {
                    s->stable_since_ms = now_ms;
                    s->stable_ref_tenths = w;
                } else if (now_ms - s->stable_since_ms >= CUP_STABLE_MS) {
                    s->stable_since_ms = 0;
                    s->tare_pending = false;
                    s->baseline_ready = false;
                    s->baseline_since_ms = 0;
                    s->phase = BREW_PHASE_ARMED;
                }
            } else {
                s->stable_since_ms = 0;
            }
        } else if (s->mode == BREW_MODE_ESPRESSO && !s->cup_zero_locked) {
            // Cup detection: sizable weight, stable for CUP_STABLE_MS.
            // v5.30: also a >=30 g rise from a clear-negative floor
            // (cup placed before the empty auto-zero landed, ending
            // near zero) counts as the first cup.
            if (!s->neg_zero_pending &&
                (w >= CUP_MIN_WEIGHT ||
                 (s->setup_min_tenths <= NEG_EMPTY_BELOW &&
                  w - s->setup_min_tenths >= CUP_MIN_WEIGHT))) {
                if (s->stable_since_ms == 0 ||
                    w - s->stable_ref_tenths > CUP_STABLE_BAND ||
                    s->stable_ref_tenths - w > CUP_STABLE_BAND) {
                    s->stable_since_ms = now_ms;
                    s->stable_ref_tenths = w;
                } else if (now_ms - s->stable_since_ms >= CUP_STABLE_MS) {
                    s->stable_since_ms = 0;
                    s->phase = BREW_PHASE_ARMED;
                    s->tare_pending = true;
                    s->baseline_ready = false;
                    s->baseline_since_ms = 0;
                    s->cup_zero_locked = true; // once per cup cycle
                    s->setup_min_tenths = 0;
                    act |= BREW_ACT_TARE | BREW_ACT_TIMER_RESET;
                }
            } else {
                s->stable_since_ms = 0;
            }
        }
        break;

    case BREW_PHASE_ARMED: {
        // v5.29: wait for a settled baseline after tare before any
        // rise counts as first drip / pour. Cup placement, tare
        // settling and flow spikes must not start the timer; only
        // liquid actually arriving (gradual rise above baseline)
        // does. A sudden load jump re-baselines instead of starting.
        if (s->mode == BREW_MODE_ESPRESSO && w < -200) {
            s->phase = BREW_PHASE_SETUP; // cup taken away again
            s->baseline_ready = false;
            s->baseline_since_ms = 0;
            break;
        }
        {
            int32_t need0 = s->mode == BREW_MODE_POUROVER
                                ? POUR_START_WEIGHT : DRIP_WEIGHT;
            uint32_t hold0 = s->mode == BREW_MODE_POUROVER
                                 ? POUR_START_HOLD_MS : DRIP_HOLD_MS;
            if (w - prev >= LOAD_JUMP_TENTHS &&
                s->above_since_ms == 0) {
                // Object placed: not liquid, re-baseline.
                s->baseline_ready = false;
                s->baseline_since_ms = now_ms;
                s->baseline_tenths = w;
                break;
            }
            if (!s->baseline_ready) {
                // v5.30 sensitive first drip: track the post-tare
                // floor; a gradual rise >=0.3 g from it starts the
                // timer even if the baseline never settled (flow
                // during dripping kept resetting the settle check,
                // so the timer only started at 10+ g). A negative
                // floor counts from 0 so tare overshoot recovering
                // to zero cannot false-start.
                if (s->baseline_since_ms == 0 ||
                    w < s->baseline_tenths) {
                    s->baseline_tenths = w;
                    s->baseline_since_ms = now_ms;
                    s->above_since_ms = 0;
                    break;
                }
                int32_t floor0 = s->baseline_tenths < 0
                                     ? 0 : s->baseline_tenths;
                if (w - floor0 >= need0) {
                    if (s->above_since_ms == 0)
                        s->above_since_ms = now_ms;
                    else if (now_ms - s->above_since_ms >= hold0) {
                        act |= start_running(s, now_ms);
                        s->above_since_ms = 0;
                    }
                    break;
                }
                s->above_since_ms = 0;
                int32_t d = w - s->baseline_tenths;
                if (d > BASELINE_BAND || flow > BASELINE_FLOW ||
                    flow < -BASELINE_FLOW) {
                    s->baseline_since_ms = now_ms;
                    if (d > BASELINE_BAND) s->baseline_tenths = w;
                } else if (now_ms - s->baseline_since_ms >=
                           BASELINE_SETTLE_MS) {
                    s->baseline_ready = true;
                    s->baseline_tenths = w;
                    s->tare_pending = false;
                }
                break;
            }
        }
        int32_t rise = w - s->baseline_tenths;
        int32_t need = s->mode == BREW_MODE_POUROVER
                           ? POUR_START_WEIGHT : DRIP_WEIGHT;
        uint32_t hold = s->mode == BREW_MODE_POUROVER
                            ? POUR_START_HOLD_MS : DRIP_HOLD_MS;
        if (w - prev >= LOAD_JUMP_TENTHS && s->above_since_ms == 0) {
            // Object placed on the tared cup/server: not liquid.
            s->baseline_ready = false;
            s->baseline_since_ms = 0;
            break;
        }
        if (rise >= need) {
            if (s->above_since_ms == 0) s->above_since_ms = now_ms;
            else if (now_ms - s->above_since_ms >= hold) {
                s->above_since_ms = 0;
                act |= start_running(s, now_ms);
            }
        } else {
            s->above_since_ms = 0;
            // Follow only downward drift; upward creep is liquid
            // arriving and must accumulate against the baseline.
            if (rise < 0 && rise > -BASELINE_BAND &&
                flow <= BASELINE_FLOW && flow >= -BASELINE_FLOW)
                s->baseline_tenths = w;
        }
        break;
    }

    case BREW_PHASE_RUNNING: {
        uint32_t elapsed = brew_elapsed_ms(s, now_ms);
        if (w > s->peak_tenths) s->peak_tenths = w;
        sample(s, w, flow, elapsed);

        // v5.29: espresso and pour-over are standalone scale modes.
        // Reaching the target weight pauses the timer once (main.c
        // beeps); weight/flow readings keep updating live and flow
        // stopping or lifting the cup/server never finishes or
        // freezes anything. Manual key resumes or ends the run.
        (void)prev;
        if (s->target_tenths > 0 && !s->target_paused &&
            w >= s->target_tenths) {
            s->target_paused = true;
            s->elapsed_ms = elapsed;
            s->curve.duration_ms = elapsed;
            s->phase = BREW_PHASE_PAUSED;
            act |= BREW_ACT_TIMER_PAUSE;
        }
        break;
    }

    case BREW_PHASE_PAUSED:
    case BREW_PHASE_DONE:
        break;
    }
    return act;
}

uint32_t brew_key(brew_state_t *s, brew_key_t key, int32_t w, uint32_t now_ms)
{
    if (s->mode == BREW_MODE_BASIC) {
        switch (key) {
        case BREW_KEY_PRIMARY: return BREW_ACT_TARE;
        case BREW_KEY_UP:
            if (s->phase == BREW_PHASE_RUNNING) {
                s->elapsed_ms = brew_elapsed_ms(s, now_ms);
                s->phase = BREW_PHASE_PAUSED;
                return BREW_ACT_TIMER_PAUSE;
            }
            if (s->phase == BREW_PHASE_SETUP)
                reset_run(s); // fresh timer: fresh curve/peak
            s->phase = BREW_PHASE_RUNNING;
            s->run_start_ms = now_ms;
            return BREW_ACT_TIMER_START;
        case BREW_KEY_DOWN:
            return BREW_ACT_TARE; // v5.35 manual tare key
        }
        return BREW_ACT_NONE;
    }

    switch (s->phase) {
    case BREW_PHASE_SETUP:
        if (key == BREW_KEY_DOWN) {
            // v5.35 explicit manual tare key in every scale mode.
            // Pour-over step 1: tare vessel, then add dose.
            if (s->mode == BREW_MODE_POUROVER)
                s->pour_vessel_tared = true;
            s->cup_zero_locked = true;
            return BREW_ACT_TARE;
        }
        if (s->mode == BREW_MODE_POUROVER) {
            // v5.35 two steps: (1) vessel on scale, DOWN (or OK)
            // tares it; (2) add dose, OK records dose only (vessel
            // excluded), tares and arms pour detection.
            if (key == BREW_KEY_PRIMARY || key == BREW_KEY_UP) {
                if (!s->pour_vessel_tared) {
                    s->pour_vessel_tared = true;
                    return BREW_ACT_TARE;
                }
                if (w <= 30) return BREW_ACT_NONE; // no dose yet
                s->dose_tenths = w;
                reset_run(s);
                s->phase = BREW_PHASE_ARMED;
                s->tare_pending = true;
                return BREW_ACT_TARE | BREW_ACT_TIMER_RESET;
            }
        } else {
            if (key == BREW_KEY_PRIMARY) {
                s->cup_zero_locked = true; // manual tare consumes this cup cycle
                return BREW_ACT_TARE;
            }
            if (key == BREW_KEY_UP) { // manual: tare and wait for drip
                reset_run(s);
                s->phase = BREW_PHASE_ARMED;
                s->tare_pending = true;
                return BREW_ACT_TARE | BREW_ACT_TIMER_RESET;
            }
        }
        break;

    case BREW_PHASE_ARMED:
        if (key == BREW_KEY_UP) { // manual start now
            s->tare_pending = false;
            return start_running(s, now_ms);
        }
        if (key == BREW_KEY_DOWN) return BREW_ACT_TARE; // manual tare
        if (key == BREW_KEY_PRIMARY) return BREW_ACT_TARE;
        break;

    case BREW_PHASE_RUNNING:
        if (key == BREW_KEY_DOWN) return BREW_ACT_TARE; // manual tare
        if (key == BREW_KEY_PRIMARY) return finish(s, now_ms); // manual end
        if (key == BREW_KEY_UP) {
            s->elapsed_ms = brew_elapsed_ms(s, now_ms);
            s->phase = BREW_PHASE_PAUSED;
            return BREW_ACT_TIMER_PAUSE;
        }
        break;

    case BREW_PHASE_PAUSED:
        if (key == BREW_KEY_DOWN) return BREW_ACT_TARE; // manual tare
        if (key == BREW_KEY_UP) {
            s->phase = BREW_PHASE_RUNNING;
            s->run_start_ms = now_ms;
            return BREW_ACT_TIMER_START;
        }
        if (key == BREW_KEY_PRIMARY) return finish(s, now_ms);
        if (key == BREW_KEY_DOWN) {
            s->phase = BREW_PHASE_SETUP;
            reset_run(s);
            return BREW_ACT_TIMER_RESET;
        }
        break;

    case BREW_PHASE_DONE:
        if (key == BREW_KEY_DOWN) return BREW_ACT_TARE; // manual tare
        if (key == BREW_KEY_PRIMARY) {
            brew_curve_t keep = s->last_done;
            s->phase = BREW_PHASE_SETUP;
            if (s->mode == BREW_MODE_POUROVER) { s->dose_tenths = 0; s->pour_vessel_tared = false; }
            reset_run(s);
            s->last_done = keep;
            return BREW_ACT_TIMER_RESET;
        }
        break;
    }
    return BREW_ACT_NONE;
}

uint32_t brew_clear_time(brew_state_t *s)
{
    if (!s || s->phase != BREW_PHASE_PAUSED) return BREW_ACT_NONE;
    brew_curve_t keep = s->last_done;
    s->phase = BREW_PHASE_SETUP;
    if (s->mode == BREW_MODE_POUROVER) { s->dose_tenths = 0; s->pour_vessel_tared = false; }
    reset_run(s);
    s->last_done = keep;
    return BREW_ACT_TIMER_RESET;
}

int32_t brew_ratio_tenths(const brew_state_t *s)
{
    if (s->dose_tenths <= 0) return 0;
    int32_t water = s->phase == BREW_PHASE_DONE ? s->curve.final_weight_tenths
                                                : s->peak_tenths;
    if (water <= 0) return 0;
    return (water * 10) / s->dose_tenths;
}

int32_t brew_avg_flow_tenths(const brew_state_t *s)
{
    uint32_t ms = s->curve.duration_ms;
    if (ms == 0 || s->curve.final_weight_tenths <= 0) return 0;
    // tenths g/s = (tenths g) * 1000 / ms
    return (int32_t)(((int64_t)s->curve.final_weight_tenths * 1000) / (int64_t)ms);
}

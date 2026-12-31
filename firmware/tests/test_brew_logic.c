#include "brew_logic.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    brew_state_t s;
    uint32_t act;

    // Pour-over: record 15.0g dose, arm, auto-start on water.
    // v5.29: reaching target pauses the timer (reading stays live in
    // the UI); lifting the server never ends/freezes; manual resume.
    brew_init(&s);
    brew_set_mode(&s, BREW_MODE_POUROVER);
    brew_set_target_tenths(&s, 2250);           // 15 g x 1:15 = 225 g
    act = brew_key(&s, BREW_KEY_DOWN, 348, 500); // step1 vessel 34.8g manual tare
    assert((act & BREW_ACT_TARE) && s.pour_vessel_tared && s.phase == BREW_PHASE_SETUP);
    act = brew_key(&s, BREW_KEY_PRIMARY, 150, 1000); // step2 dose 15.0g only
    assert(act & BREW_ACT_TARE);
    assert(s.phase == BREW_PHASE_ARMED && s.dose_tenths == 150);
    brew_update(&s, 0, 0, 1500);                // tare settling
    brew_update(&s, 0, 0, 2100);                // baseline settled
    assert(s.baseline_ready);
    brew_update(&s, 25, 30, 2600);              // water arrives
    act = brew_update(&s, 40, 30, 3200);
    assert(act & BREW_ACT_TIMER_START);
    assert(s.phase == BREW_PHASE_RUNNING);
    for (uint32_t t = 3500; t <= 60000; t += 500) {
        int32_t w = 40 + (int32_t)((t - 3200) / 25); // crosses 2250
        if (w > 2300) w = 2300;
        brew_update(&s, w, 35, t);
    }
    assert(s.curve.count > 50);
    assert(s.phase == BREW_PHASE_PAUSED);       // target reached: paused
    assert(s.target_paused);
    uint32_t frozen = brew_elapsed_ms(&s, 61000);
    brew_update(&s, 2350, 0, 62000);            // reading keeps updating
    assert(brew_elapsed_ms(&s, 63000) == frozen); // timer stays paused
    act = brew_key(&s, BREW_KEY_UP, 2350, 64000); // manual resume
    assert(act & BREW_ACT_TIMER_START);
    brew_update(&s, 2400, 0, 65000);            // past target: no re-pause
    assert(s.phase == BREW_PHASE_RUNNING);
    act = brew_update(&s, -300, 0, 66000);      // server removed: no freeze
    assert(s.phase == BREW_PHASE_RUNNING);
    assert(brew_elapsed_ms(&s, 67000) > brew_elapsed_ms(&s, 66000));
    brew_update(&s, 2250, 0, 68000);            // server back, still counts
    act = brew_key(&s, BREW_KEY_PRIMARY, 2250, 69000); // manual end only
    assert(s.phase == BREW_PHASE_DONE);
    assert(s.curve.final_weight_tenths > 1900);
    assert(brew_ratio_tenths(&s) > 120);        // > 1:12
    assert(s.last_done.valid);

    // Espresso: cup detect -> tare -> settle -> first drip starts.
    // v5.29: reaching target pauses the timer; flow stopping never
    // auto-ends; manual resume/end only.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_set_target_tenths(&s, 300);            // 30.0 g target
    brew_update(&s, 800, 0, 1000);              // 80g cup
    act = brew_update(&s, 805, 0, 2100);
    assert(act & BREW_ACT_TARE);
    assert(s.phase == BREW_PHASE_ARMED);
    brew_update(&s, 0, 0, 2500);                // tare settling
    brew_update(&s, 0, 0, 3100);                // baseline settled
    assert(s.baseline_ready && s.phase == BREW_PHASE_ARMED);
    brew_update(&s, 6, 5, 5000);                // first drip
    act = brew_update(&s, 10, 12, 5500);
    assert(act & BREW_ACT_TIMER_START);
    for (uint32_t t = 6000; t <= 33000; t += 500) {
        int32_t w = 10 + (int32_t)((t - 5500) / 80); // crosses 300
        brew_update(&s, w, 13, t);
    }
    assert(s.phase == BREW_PHASE_PAUSED);       // target: timer paused
    uint32_t esp_frozen = brew_elapsed_ms(&s, 34000);
    brew_update(&s, 360, 0, 35000);             // drips continue, live
    assert(brew_elapsed_ms(&s, 36000) == esp_frozen);
    act = brew_key(&s, BREW_KEY_UP, 360, 37000); // manual resume
    assert(act & BREW_ACT_TIMER_START);
    brew_update(&s, 360, 0, 38000);             // flow stopped
    act = brew_update(&s, 360, 0, 60000);       // long past stop delay
    assert(s.phase == BREW_PHASE_RUNNING);      // still running, not frozen
    brew_update(&s, 400, 0, 61000);             // more weight still counts
    assert(s.peak_tenths == 400);
    act = brew_key(&s, BREW_KEY_PRIMARY, 400, 62000); // manual end only
    assert(s.phase == BREW_PHASE_DONE);
    assert(s.curve.final_weight_tenths >= 350);
    assert(brew_avg_flow_tenths(&s) > 0);

    // Espresso fast cup tare: triggers ~200 ms after the cup lands
    // (placement frame + two 100 ms confirming frames), not after 1 s.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    act = brew_update(&s, 800, 0, 1000);        // cup lands, 80.0 g
    assert(!(act & BREW_ACT_TARE));
    act = brew_update(&s, 815, 0, 1100);        // bounce within band
    assert(!(act & BREW_ACT_TARE));
    act = brew_update(&s, 805, 0, 1200);        // 200 ms settled -> tare
    assert(act & BREW_ACT_TARE);
    assert(s.phase == BREW_PHASE_ARMED);

    // Small cup just above the 30 g threshold also fast-tares.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_update(&s, 350, 0, 1000);
    act = brew_update(&s, 348, 0, 1200);
    assert(act & BREW_ACT_TARE);

    // Light touch / small object (<30 g) never auto-tares, however long.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_update(&s, 200, 0, 1000);              // 20.0 g
    act = brew_update(&s, 205, 0, 3000);
    assert(!(act & BREW_ACT_TARE));
    assert(s.phase == BREW_PHASE_SETUP);

    // Still-rising load (hand pressing) keeps resetting the settle timer.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_update(&s, 400, 0, 1000);
    brew_update(&s, 600, 0, 1100);              // climbing > band
    act = brew_update(&s, 800, 0, 1200);        // still climbing
    assert(!(act & BREW_ACT_TARE));
    act = brew_update(&s, 805, 0, 1400);        // settled 200 ms -> tare
    assert(act & BREW_ACT_TARE);

    // No auto-tare during extraction, even on a big weight jump.
    brew_set_target_tenths(&s, 0);
    brew_update(&s, 0, 0, 2000);                // tare settling (ARMED)
    brew_update(&s, 0, 0, 2600);                // baseline settled
    brew_update(&s, 6, 5, 3000);                // first drip
    act = brew_update(&s, 10, 12, 3500);
    assert(act & BREW_ACT_TIMER_START);
    assert(s.phase == BREW_PHASE_RUNNING);
    act = brew_update(&s, 900, 0, 4000);        // cup-scale weight jump
    assert(!(act & BREW_ACT_TARE));
    act = brew_update(&s, 905, 0, 5000);
    assert(!(act & BREW_ACT_TARE));
    assert(s.phase == BREW_PHASE_RUNNING);

    // v5.26 cup auto-zero once per cup cycle: after it fires, adding
    // items on top / returning to SETUP with load on must not re-tare;
    // cup removed (clear negative) re-arms for the next cup.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_update(&s, 800, 0, 1000);              // cup lands
    act = brew_update(&s, 805, 0, 1200);        // settled -> tare once
    assert(act & BREW_ACT_TARE);
    assert(s.cup_zero_locked);
    brew_update(&s, 0, 0, 1500);                // tared, ARMED
    act = brew_key(&s, BREW_KEY_DOWN, 0, 1600); // manual tare key
    assert((act & BREW_ACT_TARE) && s.cup_zero_locked);
    s.phase = BREW_PHASE_SETUP;                 // return to setup
    brew_update(&s, 500, 0, 2000);              // item added on top
    act = brew_update(&s, 505, 0, 3000);        // stable: no tare, but
    assert(!(act & BREW_ACT_TARE));             // arms without 2nd zero
    assert(s.phase == BREW_PHASE_ARMED);
    s.phase = BREW_PHASE_SETUP;                 // return to setup
    brew_update(&s, 0, 0, 3500);                // item removed, near 0:
    act = brew_update(&s, 600, 0, 4000);        // near-zero must not re-arm
    act = brew_update(&s, 605, 0, 5000);
    assert(!(act & BREW_ACT_TARE) && s.cup_zero_locked);
    brew_update(&s, -800, 0, 5500);             // cup taken away
    assert(!s.cup_zero_locked);                 // re-armed
    brew_update(&s, 0, 0, 6000);                // empty scale re-zeroed
    brew_update(&s, 800, 0, 6500);              // next cup lands
    act = brew_update(&s, 805, 0, 6700);
    assert(act & BREW_ACT_TARE);                // auto-zero again

    // v5.29: cup auto-zero must NOT start extraction by itself.
    // Tare settling / flow spikes / a load jump right after zero
    // never start the timer; only a gradual rise (first drip) above
    // the settled baseline does.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_set_target_tenths(&s, 0);
    brew_update(&s, 800, 0, 1000);
    act = brew_update(&s, 805, 0, 1200);        // tare, ARMED, pending
    assert(act & BREW_ACT_TARE);
    brew_update(&s, 400, -50, 1300);            // tare applying, flow spike
    brew_update(&s, 6, 30, 1400);               // residual + flow spike
    act = brew_update(&s, 6, 30, 2000);         // sustained spike: no start
    assert(!(act & BREW_ACT_TIMER_START));
    assert(s.phase == BREW_PHASE_ARMED);
    brew_update(&s, 0, 0, 2200);                // settling to zero
    brew_update(&s, 0, 0, 2800);                // baseline settled
    assert(s.baseline_ready && s.phase == BREW_PHASE_ARMED);
    brew_update(&s, 0, 0, 5000);                // waiting: still no start
    assert(s.phase == BREW_PHASE_ARMED);
    brew_update(&s, 100, 20, 6000);             // object placed: load jump
    act = brew_update(&s, 100, 0, 7000);        // re-baselines, no start
    assert(!(act & BREW_ACT_TIMER_START));
    assert(s.phase == BREW_PHASE_ARMED);
    brew_update(&s, 100, 0, 7600);              // new baseline settled
    assert(s.baseline_ready);
    brew_update(&s, 106, 5, 9000);              // first drip above baseline
    act = brew_update(&s, 110, 12, 9500);
    assert(act & BREW_ACT_TIMER_START);
    assert(s.phase == BREW_PHASE_RUNNING);

    // Basic: tare / timer toggle / reset.
    brew_set_mode(&s, BREW_MODE_BASIC);
    assert(brew_key(&s, BREW_KEY_PRIMARY, 0, 0) & BREW_ACT_TARE);
    assert(brew_key(&s, BREW_KEY_UP, 0, 0) & BREW_ACT_TIMER_START);
    assert(brew_elapsed_ms(&s, 5000) == 5000);
    assert(brew_key(&s, BREW_KEY_UP, 0, 5000) & BREW_ACT_TIMER_PAUSE);
    assert(brew_key(&s, BREW_KEY_DOWN, 0, 6000) & BREW_ACT_TARE); // manual tare key
    // v5.41: basic timer running samples the flow curve like the
    // other scale modes; a fresh start clears the old curve.
    brew_set_mode(&s, BREW_MODE_BASIC);
    brew_update(&s, 100, 20, 1000);             // not running: no sample
    assert(s.curve.count == 0);
    brew_key(&s, BREW_KEY_UP, 100, 1000);       // start timer
    for (uint32_t t = 1500; t <= 6000; t += 500)
        brew_update(&s, 100 + (int32_t)(t / 50), 20, t);
    assert(s.curve.count > 5 && s.peak_tenths > 100);
    assert(s.curve.duration_ms >= 4000);
    brew_key(&s, BREW_KEY_UP, 220, 6000);       // pause
    uint16_t basic_pts = s.curve.count;
    brew_update(&s, 300, 20, 7000);             // paused: no sample
    assert(s.curve.count == basic_pts);
    brew_clear_time(&s);                        // back to setup
    brew_key(&s, BREW_KEY_UP, 0, 8000);         // fresh start
    assert(s.curve.count == 0 && s.peak_tenths == 0);

    // v4.5 long-press clear: only from PAUSED, all three modes.
    brew_set_mode(&s, BREW_MODE_BASIC);
    brew_key(&s, BREW_KEY_UP, 0, 0);
    assert(brew_clear_time(&s) == BREW_ACT_NONE); // running: no-op
    brew_key(&s, BREW_KEY_UP, 0, 4000);          // pause at 4 s
    assert(brew_elapsed_ms(&s, 9000) == 4000);
    assert(brew_clear_time(&s) & BREW_ACT_TIMER_RESET);
    assert(s.phase == BREW_PHASE_SETUP && brew_elapsed_ms(&s, 9000) == 0);
    // Espresso paused -> clear back to setup.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_key(&s, BREW_KEY_UP, 0, 0);             // armed
    brew_key(&s, BREW_KEY_UP, 0, 1000);          // running
    brew_key(&s, BREW_KEY_UP, 100, 6000);        // paused
    assert(brew_clear_time(&s) & BREW_ACT_TIMER_RESET);
    assert(s.phase == BREW_PHASE_SETUP && brew_elapsed_ms(&s, 9000) == 0);
    // Pour-over paused -> clear, dose dropped.
    brew_set_mode(&s, BREW_MODE_POUROVER);
    brew_key(&s, BREW_KEY_DOWN, 348, 0);         // vessel tare
    brew_key(&s, BREW_KEY_PRIMARY, 150, 0);      // dose 15.0 g, armed
    brew_key(&s, BREW_KEY_UP, 0, 1000);          // running
    brew_key(&s, BREW_KEY_UP, 500, 30000);       // paused
    assert(brew_clear_time(&s) & BREW_ACT_TIMER_RESET);
    assert(s.phase == BREW_PHASE_SETUP && s.dose_tenths == 0);

    // v5.29: low flow never auto-ends a standalone scale run, even
    // far past the old stop delay; target pause is the only auto
    // timer stop, and it does not fire below target.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_set_stop_delay_ms(&s, 8000);
    brew_set_target_tenths(&s, 360);
    brew_key(&s, BREW_KEY_UP, 0, 0);            // armed
    brew_update(&s, 0, 0, 500);                 // tare settling
    brew_update(&s, 0, 0, 1100);                // baseline settled
    brew_update(&s, 6, 5, 2000);                // first drip
    brew_update(&s, 10, 12, 2500);              // running
    assert(s.phase == BREW_PHASE_RUNNING);
    for (uint32_t t = 3000; t <= 20000; t += 500)
        brew_update(&s, 300, 15, t);            // below target
    brew_update(&s, 300, 0, 21000);             // flow stopped
    brew_update(&s, 300, 0, 40000);             // way past stop delay
    assert(s.phase == BREW_PHASE_RUNNING);      // no auto-end
    act = brew_update(&s, 360, 5, 41000);       // target reached
    assert(act & BREW_ACT_TIMER_PAUSE);
    assert(s.phase == BREW_PHASE_PAUSED);
    // Delay/target survive mode switches; delay clamps at 30 s.
    brew_set_mode(&s, BREW_MODE_BASIC);
    assert(s.stop_delay_ms == 8000);
    assert(s.target_tenths == 360);
    brew_set_stop_delay_ms(&s, 999999);
    assert(s.stop_delay_ms == 30000);


    // v5.30: connect/entry at -56.3 g (tared cup taken away).
    // Stable negative auto-zeroes the empty scale once, re-arms;
    // first cup then tares and arms, drip starts extraction.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_set_target_tenths(&s, 300);
    act = brew_update(&s, -563, 0, 1000);
    assert(!(act & BREW_ACT_TARE_EMPTY));       // not yet stable
    act = brew_update(&s, -563, 0, 1600);
    assert(act & BREW_ACT_TARE_EMPTY);
    assert(!s.cup_zero_locked && s.phase == BREW_PHASE_SETUP);
    act = brew_update(&s, -563, 0, 1700);       // pending: no repeat
    assert(!(act & BREW_ACT_TARE_EMPTY));
    brew_update(&s, 0, 0, 1800);                // empty zero applied
    brew_update(&s, 563, 0, 2500);              // first cup lands
    act = brew_update(&s, 565, 0, 2700);
    assert(act & BREW_ACT_TARE);
    assert(s.phase == BREW_PHASE_ARMED);        // text -> drip wait
    brew_update(&s, 0, 0, 3000);
    brew_update(&s, 0, 0, 3600);                // baseline settled
    assert(s.baseline_ready);
    brew_update(&s, 6, 5, 5000);                // first drip
    act = brew_update(&s, 10, 12, 5500);
    assert(act & BREW_ACT_TIMER_START);
    assert(s.phase == BREW_PHASE_RUNNING);

    // v5.30: cup placed before the empty auto-zero (rise from the
    // negative floor ending near zero) is the first cup: tare+arm,
    // no second cup needed.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_update(&s, -563, 0, 1000);
    brew_update(&s, 0, 0, 1300);                // cup lands, ~0
    act = brew_update(&s, 2, 0, 1500);          // settled
    assert(act & BREW_ACT_TARE);
    assert(s.phase == BREW_PHASE_ARMED && s.cup_zero_locked);
    brew_update(&s, 0, 0, 2000);
    brew_update(&s, 0, 0, 2600);
    assert(s.baseline_ready);
    brew_update(&s, 6, 5, 4000);
    act = brew_update(&s, 10, 12, 4500);
    assert(act & BREW_ACT_TIMER_START);

    // v5.32: pour-over never auto-zeroes (no cup auto-zero, no
    // negative empty zero); basic SETUP still empty-zeroes.
    brew_set_mode(&s, BREW_MODE_POUROVER);
    brew_update(&s, -563, 0, 1000);
    act = brew_update(&s, -560, 0, 1600);
    assert(!(act & BREW_ACT_TARE_EMPTY));
    act = brew_update(&s, -560, 0, 5000);
    assert(!(act & (BREW_ACT_TARE_EMPTY | BREW_ACT_TARE)));
    // Vessel on scale: no auto tare however long/stable.
    brew_update(&s, 800, 0, 6000);
    act = brew_update(&s, 805, 0, 9000);
    assert(!(act & BREW_ACT_TARE) && s.phase == BREW_PHASE_SETUP);
    // OK with no dose tares vessel only, stays weighing dose.
    brew_set_mode(&s, BREW_MODE_POUROVER);
    act = brew_key(&s, BREW_KEY_PRIMARY, 0, 1000);
    assert((act & BREW_ACT_TARE) && s.phase == BREW_PHASE_SETUP);
    // After target pause, server removed / reading falls: no zero.
    brew_set_target_tenths(&s, 2250);
    brew_key(&s, BREW_KEY_PRIMARY, 150, 2000); // vessel already tared above
    brew_update(&s, 0, 0, 2600);
    brew_update(&s, 0, 0, 3200);
    brew_update(&s, 25, 30, 4000);
    brew_update(&s, 40, 30, 4600);
    assert(s.phase == BREW_PHASE_RUNNING);
    act = brew_update(&s, 2250, 0, 60000);
    assert(act & BREW_ACT_TIMER_PAUSE && s.target_paused);
    act = brew_update(&s, -800, 0, 62000);
    assert(!(act & (BREW_ACT_TARE_EMPTY | BREW_ACT_TARE)));
    act = brew_update(&s, -800, 0, 70000);
    assert(!(act & (BREW_ACT_TARE_EMPTY | BREW_ACT_TARE)));
    assert(s.phase == BREW_PHASE_PAUSED);
    brew_set_mode(&s, BREW_MODE_BASIC);
    brew_update(&s, -563, 0, 1000);
    act = brew_update(&s, -563, 0, 1600);
    assert(act & BREW_ACT_TARE_EMPTY);


    // v5.30 sensitive first drip: liquid arriving before the
    // baseline settles (flow high) starts at ~0.3-0.5 g, with the
    // detection hold backfilled into elapsed.
    brew_set_mode(&s, BREW_MODE_ESPRESSO);
    brew_set_target_tenths(&s, 300);
    brew_update(&s, 563, 0, 1000);              // cup lands
    act = brew_update(&s, 565, 0, 1200);        // tare, ARMED
    assert(act & BREW_ACT_TARE);
    brew_update(&s, 0, 0, 1400);                // tared floor
    brew_update(&s, 2, 8, 1600);                // first drops, flow up
    act = brew_update(&s, 4, 12, 1800);         // 0.4 g: crossing
    assert(!(act & BREW_ACT_TIMER_START));
    act = brew_update(&s, 7, 15, 2000);         // hold confirmed
    assert(act & BREW_ACT_TIMER_START);
    assert(s.phase == BREW_PHASE_RUNNING);
    assert(brew_elapsed_ms(&s, 2000) == 200);   // backfilled hold
    // Reach target: timer pauses, reading stays live.
    act = brew_update(&s, 300, 10, 30000);
    assert(act & BREW_ACT_TIMER_PAUSE && s.target_paused);
    // v5.30: reading falls / cup lifted (log w=-454) after target:
    // no re-arm, no auto-zero, final state kept.
    act = brew_update(&s, -454, 0, 32000);
    assert(!(act & BREW_ACT_TARE_EMPTY));
    assert(s.cup_zero_locked && s.phase == BREW_PHASE_PAUSED);
    act = brew_update(&s, -454, 0, 34000);
    assert(!(act & BREW_ACT_TARE_EMPTY) && s.cup_zero_locked);
    // v5.33: cup back on scale stable after target: no tare ever.
    act = brew_update(&s, 800, 0, 34200);
    assert(!(act & (BREW_ACT_TARE | BREW_ACT_TARE_EMPTY)));
    act = brew_update(&s, 805, 0, 34600);
    assert(!(act & (BREW_ACT_TARE | BREW_ACT_TARE_EMPTY)));
    assert(s.phase == BREW_PHASE_PAUSED && s.target_paused);
    // v5.35 DOWN is explicit manual tare even paused.
    act = brew_key(&s, BREW_KEY_DOWN, -454, 34900);
    assert(act & BREW_ACT_TARE);
    // Manual reset ends the cycle: negative empty-zero works again.
    brew_clear_time(&s);
    assert(s.phase == BREW_PHASE_SETUP && !s.target_paused);
    brew_update(&s, -454, 0, 36000);
    act = brew_update(&s, -454, 0, 36600);
    assert(act & BREW_ACT_TARE_EMPTY);

    printf("brew logic tests PASS\n");
    return 0;
}

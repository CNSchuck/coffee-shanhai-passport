#include "make_logic.h"
#include "cera_control.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static recipe_t test_recipe(int16_t preinf_s, int16_t pause_s,
                            int16_t target_tenths)
{
    recipe_t r;
    memset(&r, 0, sizeof(r));
    strcpy(r.name, "test");
    r.temp_c = 92;
    r.flow_ml_s_tenths = 18;
    r.preinf_s = preinf_s;
    r.pause_s = pause_s;
    r.extract_s = 60; // long: weight stop wins unless a test sets it
    r.target_tenths = target_tenths;
    return r;
}

int main(void)
{
    make_state_t s;
    uint32_t act;

    // Presets: fields and estimated totals (preinf+pause+target/flow).
    recipe_t presets[RECIPE_COUNT];
    recipe_defaults(presets);
    assert(strcmp(presets[0].name, "轻快果酸") == 0);
    assert(presets[0].temp_c == 92 && presets[0].flow_ml_s_tenths == 20);
    assert(presets[0].preinf_s == 6 && presets[0].pause_s == 3);
    assert(presets[0].target_tenths == 360 && presets[0].extract_s == 18);
    assert(strcmp(presets[1].name, "经典意式") == 0);
    assert(presets[1].temp_c == 92 && presets[1].flow_ml_s_tenths == 18);
    assert(presets[1].preinf_s == 5 && presets[1].pause_s == 2);
    assert(presets[1].target_tenths == 360 && presets[1].extract_s == 20);
    assert(strcmp(presets[2].name, "甜感浓缩") == 0);
    assert(presets[2].temp_c == 90 && presets[2].flow_ml_s_tenths == 15);
    assert(presets[2].preinf_s == 8 && presets[2].pause_s == 4);
    assert(presets[2].target_tenths == 340 && presets[2].extract_s == 23);
    assert(recipe_est_total_s(&presets[0]) == 27); // 6+3+18
    assert(recipe_est_total_s(&presets[1]) == 27); // 5+2+20
    assert(recipe_est_total_s(&presets[2]) == 35); // 8+4+23

    // Clamp: every field pinned to its range, both ends.
    recipe_t r = test_recipe(-5, 99, 5000);
    r.temp_c = 120;
    r.flow_ml_s_tenths = 1;
    recipe_clamp(&r);
    assert(r.temp_c == 95 && r.flow_ml_s_tenths == 5); // machine temp cap
    assert(r.preinf_s == 0 && r.pause_s == 30 && r.target_tenths == 800);
    r.extract_s = 999; recipe_clamp(&r); assert(r.extract_s == 60);
    r.extract_s = 0; recipe_clamp(&r); assert(r.extract_s == 15);
    r.temp_c = 50;
    r.flow_ml_s_tenths = 99;
    r.target_tenths = 10;
    recipe_clamp(&r);
    assert(r.temp_c == 80 && r.flow_ml_s_tenths == 50);
    assert(r.target_tenths == 100);
    assert(recipe_est_total_s(&r) > 0); // clamped copy, no div-by-zero

    // PREP: cup settles -> tare once only; cup removed -> can tare again.
    make_init(&s);
    assert(s.phase == MAKE_IDLE);
    make_start_prep(&s, &presets[1], 1000);
    assert(s.phase == MAKE_PREP && !s.cup_tared);
    act = make_update(&s, 200, 0, 1000);        // 20 g touch: too light
    assert(!(act & MAKE_ACT_TARE));
    act = make_update(&s, 800, 0, 2000);        // cup lands, 80.0 g
    assert(!(act & MAKE_ACT_TARE));
    act = make_update(&s, 815, 0, 2100);        // bounce within band
    assert(!(act & MAKE_ACT_TARE));
    act = make_update(&s, 805, 0, 2200);        // settled 200 ms -> tare
    assert(act == MAKE_ACT_TARE);
    assert(s.cup_tared && s.phase == MAKE_PREP);
    act = make_update(&s, 5, 0, 2300);          // tared, cup still there
    assert(act == MAKE_ACT_NONE);
    act = make_update(&s, 800, 0, 5000);        // weight again: no re-tare
    assert(act == MAKE_ACT_NONE);
    act = make_update(&s, 805, 0, 6000);
    assert(act == MAKE_ACT_NONE);
    make_update(&s, -800, 0, 7000);             // cup lifted off: re-arm
    assert(!s.cup_tared);
    make_update(&s, 800, 0, 8000);              // next cup
    act = make_update(&s, 800, 0, 8200);
    assert(act == MAKE_ACT_TARE);

    // Full run: heating timeout -> preinf -> pause -> extract -> target.
    r = test_recipe(5, 2, 360);
    make_start_prep(&s, &r, 10000);
    act = make_begin(&s, 11000);
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_HEATING);
    assert(make_phase_remaining_ms(&s, 11000) == MAKE_HEAT_SIM_MS);
    assert(make_elapsed_ms(&s, 15000) == 0);    // brew not started yet
    make_update(&s, 0, 0, 18999);               // 1 ms before timeout
    assert(s.phase == MAKE_HEATING);
    make_update(&s, 0, 0, 19000);               // simulated heat done
    assert(s.phase == MAKE_PREINF);
    assert(make_phase_remaining_ms(&s, 19000) == 5000);
    assert(make_elapsed_ms(&s, 21000) == 2000);
    make_update(&s, 0, 0, 23999);
    assert(s.phase == MAKE_PREINF);
    make_update(&s, 0, 0, 24000);
    assert(s.phase == MAKE_PAUSE);
    assert(make_phase_remaining_ms(&s, 24000) == 2000);
    make_update(&s, 0, 0, 26000);
    assert(s.phase == MAKE_EXTRACT);
    assert(s.preinf_ms == 7000);                // 5 s preinf + 2 s pause
    assert(make_phase_remaining_ms(&s, 26000) == 0);
    assert(make_extract_elapsed_ms(&s, 26000) == 0);
    // 1.8 g/s for 20 s reaches the 36.0 g target at t=46000.
    act = MAKE_ACT_NONE;
    for (uint32_t t = 26000; t <= 46000; t += 500) {
        int32_t w = (int32_t)((t - 26000) * 18 / 1000);
        act = make_update(&s, w, 18, t);
        if (t < 46000) assert(act == MAKE_ACT_NONE);
    }
    assert(act == (MAKE_ACT_BEEP | MAKE_ACT_SAVE_HISTORY | MAKE_ACT_TARGET));
    assert(s.phase == MAKE_DONE && s.target_reached);
    assert(s.final_tenths == 360);
    assert(s.total_ms == 27000);                // 19000 -> 46000
    assert(s.preinf_ms == 7000 && s.extract_ms == 20000);
    assert(s.curve.count == 41);                // 2 pts/s, both ends incl.
    assert(s.curve.valid && s.curve.final_weight_tenths == 360);
    assert(make_elapsed_ms(&s, 99999) == 27000); // frozen in DONE
    assert(make_extract_elapsed_ms(&s, 99999) == 20000);

    // History entry from that run (curve short enough: copied as-is).
    history_entry_t entry;
    make_to_history(&s, &entry);
    assert(strcmp(entry.name, "test") == 0 && entry.temp_c == 92);
    assert(entry.target_tenths == 360 && entry.final_tenths == 360);
    assert(entry.total_ms == 27000 && entry.preinf_ms == 7000);
    assert(entry.extract_ms == 20000);
    assert(entry.curve_count == 41);
    assert(entry.curve_w[0] == 0 && entry.curve_w[40] == 360);
    assert(entry.curve_f[40] == 18);

    // One late update jumps heating+preinf+pause, timing stays scheduled.
    r = test_recipe(5, 2, 360);
    make_start_prep(&s, &r, 0);
    make_begin(&s, 1000);
    make_update(&s, 0, 0, 1000 + MAKE_HEAT_SIM_MS + 7000);
    assert(s.phase == MAKE_EXTRACT);
    assert(s.preinf_ms == 7000);
    assert(make_extract_elapsed_ms(&s, 16000) == 0);

    // Skip heating; pause_s=0 goes preinf -> extract directly.
    // Manual stop in extract saves history, final = peak, no TARGET.
    r = test_recipe(3, 0, 360);
    make_start_prep(&s, &r, 1000);
    make_begin(&s, 2000);
    act = make_skip_heating(&s, 2500);          // user: already hot
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_PREINF);
    assert(make_phase_remaining_ms(&s, 2500) == 3000);
    make_update(&s, 0, 0, 5499);
    assert(s.phase == MAKE_PREINF);
    make_update(&s, 0, 0, 5500);
    assert(s.phase == MAKE_EXTRACT && s.preinf_ms == 3000);
    make_update(&s, 100, 15, 10000);
    make_update(&s, 150, 15, 11000);            // peak 15.0 g
    make_update(&s, 120, 0, 12000);             // settles back a little
    act = make_stop(&s, 12500);
    assert(act == (MAKE_ACT_BEEP | MAKE_ACT_SAVE_HISTORY));
    assert(s.phase == MAKE_DONE && !s.target_reached);
    assert(s.final_tenths == 150);              // peak, not last weight
    assert(s.total_ms == 10000 && s.extract_ms == 7000);
    assert(make_stop(&s, 13000) == MAKE_ACT_NONE); // DONE: no-op

    // Manual stop during preinf: DONE but nothing saved.
    r = test_recipe(5, 2, 360);
    make_start_prep(&s, &r, 0);
    make_begin(&s, 0);
    make_skip_heating(&s, 1000);
    make_update(&s, 10, 2, 3000);               // a drip during preinf
    act = make_stop(&s, 3000);
    assert(act == MAKE_ACT_BEEP);
    assert(s.phase == MAKE_DONE && !s.target_reached);
    assert(s.total_ms == 2000 && s.preinf_ms == 2000 && s.extract_ms == 0);

    // Stop in PREP / HEATING returns to IDLE, no actions.
    make_start_prep(&s, &r, 0);
    assert(make_stop(&s, 100) == MAKE_ACT_NONE && s.phase == MAKE_IDLE);
    make_start_prep(&s, &r, 0);
    make_begin(&s, 100);
    assert(make_stop(&s, 200) == MAKE_ACT_NONE && s.phase == MAKE_IDLE);
    // begin/skip are no-ops outside their phases.
    assert(make_begin(&s, 300) == MAKE_ACT_NONE && s.phase == MAKE_IDLE);
    assert(make_skip_heating(&s, 300) == MAKE_ACT_NONE);

    // Long extraction: curve down-sampled to 60 pts, ends preserved.
    // preinf_s=0 and pause_s=0: skipping heating lands in EXTRACT.
    r = test_recipe(0, 0, 800);
    make_start_prep(&s, &r, 0);
    make_begin(&s, 0);
    make_skip_heating(&s, 1000);
    assert(s.phase == MAKE_EXTRACT && s.preinf_ms == 0);
    act = MAKE_ACT_NONE;
    for (uint32_t t = 1000; t <= 61000; t += 500) {
        act = make_update(&s, (int32_t)((t - 1000) / 100), 10, t);
    }
    assert(s.curve.count == 121);
    // extract_s=60 limit hits at t=61000 (v4.5 dual stop).
    assert(act & MAKE_ACT_TIME);
    assert(act & MAKE_ACT_SAVE_HISTORY);
    make_to_history(&s, &entry);
    assert(entry.curve_count == HISTORY_CURVE_PTS);
    assert(entry.curve_w[0] == 0);
    assert(entry.curve_w[HISTORY_CURVE_PTS - 1] == 600);
    for (uint16_t i = 1; i < entry.curve_count; i++) {
        assert(entry.curve_w[i] >= entry.curve_w[i - 1]);
    }

    // History: newest first, capped at HISTORY_MAX, oldest dropped.
    history_t h;
    history_init(&h);
    assert(h.count == 0);
    for (int32_t i = 0; i < 10; i++) {
        memset(&entry, 0, sizeof(entry));
        entry.final_tenths = i;
        history_push(&h, &entry);
    }
    assert(h.count == HISTORY_MAX);
    assert(h.e[0].final_tenths == 9);           // newest
    assert(h.e[HISTORY_MAX - 1].final_tenths == 2); // 0 and 1 dropped

    // Flow slider mapping: level ~= flow(mL/s) * 4, clamped 1..15.
    r = test_recipe(5, 2, 360);
    r.flow_ml_s_tenths = 20; assert(recipe_flow_level(&r) == 8);
    r.flow_ml_s_tenths = 18; assert(recipe_flow_level(&r) == 7);
    r.flow_ml_s_tenths = 15; assert(recipe_flow_level(&r) == 6);
    r.flow_ml_s_tenths = 5;  assert(recipe_flow_level(&r) == 2);
    r.flow_ml_s_tenths = 50; assert(recipe_flow_level(&r) == 15);
    assert(recipe_flow_level(NULL) == 8);

    // Real heating hold: HEATING never auto-advances; user confirm does.
    r = test_recipe(5, 2, 360);
    make_start_prep(&s, &r, 0);
    make_begin_ex(&s, 1000, true);
    assert(s.phase == MAKE_HEATING && s.heating_hold);
    make_update(&s, 0, 0, 1000 + MAKE_HEAT_SIM_MS + 60000);
    assert(s.phase == MAKE_HEATING); // still waiting for the user
    assert(make_phase_remaining_ms(&s, 99999) == 0);
    make_skip_heating(&s, 70000);
    assert(s.phase == MAKE_PREINF);

    // v4.1 auto-extract: default on, 3 s countdown, expiry starts brew.
    make_init(&s);
    assert(s.auto_extract_enabled && s.early_stop_tenths == 0);
    assert(s.auto_countdown_s == 3); // v5.4 default countdown
    r = test_recipe(5, 2, 360);
    make_start_prep(&s, &r, 0);
    make_begin_ex(&s, 1000, true);
    assert(!make_arm_auto_extract(&s, 2000)); // cup not tared: no arm
    make_start_prep(&s, &r, 0);
    make_update(&s, 800, 0, 100);             // cup lands
    act = make_update(&s, 800, 0, 300);       // settled -> tare
    assert(act == MAKE_ACT_TARE && s.cup_tared);
    make_begin_ex(&s, 1000, true);
    assert(make_arm_auto_extract(&s, 5000));  // reached temp at 5 s
    assert(make_auto_extract_remaining_ms(&s, 5000) == 3000);
    assert(make_auto_extract_remaining_ms(&s, 6500) == 1500);
    assert(!make_arm_auto_extract(&s, 6500)); // already counting
    act = make_update(&s, 0, 0, 7999);
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_HEATING);
    act = make_update(&s, 0, 0, 8000);        // expiry
    assert(act == MAKE_ACT_AUTO_EXTRACT && s.phase == MAKE_PREINF);
    assert(make_auto_extract_remaining_ms(&s, 8000) == 0);

    // v5.4 countdown setting: clamp 0..10; 0 = immediate expiry.
    make_set_auto_countdown_s(&s, 99);
    assert(s.auto_countdown_s == 10);
    make_set_auto_countdown_s(&s, -1);
    assert(s.auto_countdown_s == 0);
    make_start_prep(&s, &r, 0);
    assert(s.auto_countdown_s == 0); // survives prep
    make_mark_cup_ready(&s);
    make_begin_ex(&s, 1000, true);
    assert(make_arm_auto_extract(&s, 2000));
    act = make_update(&s, 0, 0, 2000); // 0 s: expires at once
    assert(act == MAKE_ACT_AUTO_EXTRACT && s.phase == MAKE_PREINF);
    make_set_auto_countdown_s(&s, 5);
    make_start_prep(&s, &r, 0);
    make_mark_cup_ready(&s);
    make_begin_ex(&s, 1000, true);
    assert(make_arm_auto_extract(&s, 2000));
    assert(make_auto_extract_remaining_ms(&s, 2000) == 5000);
    make_cancel_auto_extract(&s);
    make_set_auto_countdown_s(&s, 3);

    // Cancel: back to waiting; OK (skip heating) still works after.
    make_start_prep(&s, &r, 0);
    make_mark_cup_ready(&s);                  // manual tare in PREP
    assert(s.cup_tared);
    make_begin_ex(&s, 1000, true);
    assert(make_arm_auto_extract(&s, 2000));
    assert(make_cancel_auto_extract(&s));     // any key
    assert(!make_cancel_auto_extract(&s));    // nothing to cancel
    act = make_update(&s, 0, 0, 60000);       // long past deadline
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_HEATING);
    make_skip_heating(&s, 61000);
    assert(s.phase == MAKE_PREINF);

    // Setting off: never arms (v4 behaviour). Settings survive prep.
    make_set_auto_extract(&s, false);
    make_start_prep(&s, &r, 0);
    assert(!s.auto_extract_enabled);
    make_mark_cup_ready(&s);
    make_begin_ex(&s, 1000, true);
    assert(!make_arm_auto_extract(&s, 2000));
    make_set_auto_extract(&s, true);
    assert(make_arm_auto_extract(&s, 3000));
    make_set_auto_extract(&s, false);         // turning off cancels
    assert(!s.auto_countdown_active);
    make_set_auto_extract(&s, true);

    // Cup lifted during countdown cancels and disarms cup-ready.
    make_start_prep(&s, &r, 0);
    make_mark_cup_ready(&s);
    make_begin_ex(&s, 1000, true);
    assert(make_arm_auto_extract(&s, 2000));
    act = make_update(&s, -800, 0, 3000);     // cup removed
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_HEATING);
    assert(!s.auto_countdown_active && !s.cup_tared);
    act = make_update(&s, 0, 0, 9000);        // cup put back near zero
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_HEATING);
    act = make_update(&s, 0, 0, 9200);        // settled: re-confirmed
    assert(act == MAKE_ACT_NONE && s.cup_tared); // no second tare needed
    assert(make_arm_auto_extract(&s, 9300));

    // Early-stop offset: stops at target - offset; clamped 0..5.0 g.
    make_set_early_stop_tenths(&s, 20);       // 2.0 g
    assert(s.early_stop_tenths == 20);
    make_set_early_stop_tenths(&s, 999);
    assert(s.early_stop_tenths == MAKE_EARLY_STOP_MAX_TENTHS);
    make_set_early_stop_tenths(&s, -5);
    assert(s.early_stop_tenths == 0);
    make_set_early_stop_tenths(&s, 20);
    r = test_recipe(0, 0, 360);
    make_start_prep(&s, &r, 0);
    assert(s.early_stop_tenths == 20);        // survives prep
    make_begin_ex(&s, 1000, true);
    make_skip_heating(&s, 2000);
    assert(s.phase == MAKE_EXTRACT);
    act = make_update(&s, 339, 18, 3000);     // 33.9 g: not yet
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_EXTRACT);
    act = make_update(&s, 340, 18, 4000);     // 36.0 - 2.0 = 34.0 g
    assert(act & MAKE_ACT_TARGET);
    assert(s.phase == MAKE_DONE && s.target_reached);
    assert(s.final_tenths == 340);
    make_set_early_stop_tenths(&s, 0);        // restore default

    // v4.5 dual auto-stop: extract time limit stops before target.
    r = test_recipe(0, 0, 360);
    r.extract_s = 15;
    make_start_prep(&s, &r, 0);
    make_begin_ex(&s, 1000, true);
    make_skip_heating(&s, 2000);
    assert(s.phase == MAKE_EXTRACT);
    act = make_update(&s, 100, 10, 16999); // 14.999 s, 10.0 g
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_EXTRACT);
    act = make_update(&s, 110, 10, 17000); // 15 s limit
    assert(act == (MAKE_ACT_BEEP | MAKE_ACT_SAVE_HISTORY | MAKE_ACT_TIME));
    assert(s.phase == MAKE_DONE && s.time_reached && !s.target_reached);
    assert(s.extract_ms == 15000 && s.final_tenths == 110);
    // Weight first: target hit before the time limit reports TARGET.
    make_start_prep(&s, &r, 0);
    make_begin_ex(&s, 1000, true);
    make_skip_heating(&s, 2000);
    act = make_update(&s, 360, 10, 5000);
    assert(act & MAKE_ACT_TARGET && !(act & MAKE_ACT_TIME));
    assert(s.target_reached && !s.time_reached);

    // v5.9 no scale: heating countdown arms, stale/huge weight never
    // target-stops, extract-time limit stops, final weight stays 0.
    r = test_recipe(0, 0, 360);
    r.extract_s = 15;
    make_start_prep(&s, &r, 0);
    make_set_use_weight(&s, false);
    make_mark_cup_ready(&s);
    make_begin_ex(&s, 1000, true);
    assert(make_arm_auto_extract(&s, 2000)); // countdown 3 s default
    act = make_update(&s, -500, 0, 3000);    // no cup-lift cancel
    assert(act == MAKE_ACT_NONE && s.auto_countdown_active);
    act = make_update(&s, 0, 0, 5000);       // expiry -> auto-extract
    assert(act & MAKE_ACT_AUTO_EXTRACT);
    assert(s.phase == MAKE_EXTRACT);
    act = make_update(&s, 9999, 99, 6000);   // bogus weight ignored
    assert(act == MAKE_ACT_NONE && s.phase == MAKE_EXTRACT);
    act = make_update(&s, 9999, 99, 19999);  // 14.999 s of extract
    assert(act == MAKE_ACT_NONE);
    act = make_update(&s, 9999, 99, 20000);  // 15 s limit -> time stop
    assert(act & MAKE_ACT_TIME && !(act & MAKE_ACT_TARGET));
    assert(s.phase == MAKE_DONE && s.time_reached && !s.target_reached);
    assert(s.final_tenths == 0 && s.extract_ms == 15000);
    // Default after a fresh prep is use_weight=true again.
    make_start_prep(&s, &r, 0);
    assert(s.use_weight);

    // CERA58 control stub (off-device): nothing connected, nothing sent.
    cera_init();
    assert(!cera_connected());
    assert(cera_water_temp_c() == -1);
    assert(!cera_set_temp_c(92));
    assert(!cera_start_heating());
    assert(!cera_start_brew());
    assert(!cera_stop());

    printf("make logic tests PASS\n");
    return 0;
}

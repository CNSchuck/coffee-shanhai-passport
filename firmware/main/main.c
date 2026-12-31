// FoloToy AI Passport as external display/controller for Timemore DOT
// scale + CERA58 (PCM03S-MAX) coffee machine. v5.2: two modes in a
// deep-navy UI modelled on the reference video -- DOT scale mode
// (boot page, brew menu, espresso/pour-over/basic pages with big
// weight, colour flow readout, orange MM:SS.s timer, flow curve with
// peak, target-weight reminder with four ascending tones, settings
// sub-pages stored in NVS) and CERA+ control mode (one-press
// full-auto home, dual start buttons, extraction settings) entered
// from the brew menu. v4.8 key-diagnosis line and disabled LVGL
// animations are kept (menu highlight moves instantly, screens
// hard-switch); do not re-enable lv_anim until keys are confirmed
// good on device. Logic layers are reused from v4.x; the
// reservation command is never sent.
//
// Keys (v5.0): DOT brew page UP timer/dose, DOWN reset, OK
// tare/finish, long UP clear/review, long DOWN or OK double opens
// the brew menu, hold OK 2 s powers the scale off. Menu/settings:
// UP/DOWN select or adjust, OK enter/toggle, long DOWN back, long
// OK back (setting, default on). CERA+: UP/DOWN select/adjust, OK
// confirm, long DOWN back one level (home -> brew menu).
#include "ble_scale.h"
#include "brew_logic.h"
#include "bsp_audio.h"
#include "bsp_battery.h"
#include "bsp_button.h"
#include "bsp_display.h"
#include "cera_control.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "font_cn.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "make_logic.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "recipe.h"
#include "scale_offset.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "dot_display";

// v5.41: firmware version lives only in 功能设置 (固件号/作者 rows);
// the boot page no longer shows it.
#define FW_VERSION "v5.41"

// Deep-navy palette (v5, reference-video style): solid navy
// background (no full-screen gradient: LVGL layer rendering starved
// the single core in v4.6-v5.5), blue-grey cards, white bold
// numbers, cyan menu icons, bright-blue selection bar, green
// reminder/flow, orange timer/flow.
#define COL_BG     0x0A1830 // deep navy, solid
#define COL_CARD   0x12233F // card on navy
#define COL_CARD2  0x182C4D // lighter card
#define COL_INK    0xFFFFFF
#define COL_DIM    0x9FB4D0 // secondary text on navy
#define COL_HINT   0xC7D6EE // key hints: readable on navy
#define COL_SEG    0x1B3050 // segment / track background
#define COL_GOLD   0x1E6FEB // primary buttons / selection bar (blue)
#define COL_GOLD_BG 0x173A66
#define COL_BLUE   0x2DD4E8 // cyan icons / cursor
#define COL_GREEN  0x2ECC71 // reminder / high flow / done
#define COL_ORANGE 0xFF8A2A // timer / low flow
#define COL_RED    0xFF4D4D // temperature / emergency stop
#define COL_RED_BG  0x3A1620
#define COL_GRID   0x24405F
#define COL_YELLOW  0xFFC21F // DOT logo / adjust highlight / target curve

#define FONT_CN14 (&font_cn14)
#define FONT_CN16 (&font_cn16)

typedef struct {
    bsp_btn_t btn;
    bsp_btn_ev_t event;
} input_event_t;

static QueueHandle_t s_input_queue;
// v4.8 key diagnosis: raw = events from BSP callback, handled = events
// reaching handle_input. Shown on screen + serial so one photo/log
// tells whether ADC, callback, queue or handler is dead.
static volatile uint32_t s_key_raw_count;
static volatile uint32_t s_key_handled_count;
static volatile int s_key_last_btn = -1;
static volatile int s_key_last_ev = -1;
static QueueHandle_t s_beep_queue;
// v5.21 Passport own battery (CW2017 fuel gauge via BSP). Read in a
// low-priority task, cached here; UI ticks only read the cache so I2C
// never runs in the LVGL task. -1 = unknown/unavailable.
static volatile int s_passport_soc = -1;
static volatile int s_passport_mv = -1;
static brew_state_t s_brew;
static bool s_review; // showing last completed curve

// ---- v5 DOT pages + settings (NVS) ----
typedef enum {
    DOT_BOOT = 0, DOT_BREW, DOT_MENU, DOT_SETTINGS, DOT_SET_DISPLAY,
    DOT_SET_BREW, DOT_SET_POWER, DOT_SET_CONNECT,
} dot_page_t;
static dot_page_t s_dot_page = DOT_BOOT;
static uint32_t s_boot_until_ms;
static int s_dot_sel;
static bool s_dot_adjust;
static uint32_t s_last_key_ms;
static int s_set_brightness = 3;      // 1..5
static int s_set_volume = 7;          // 0..10, 0 = mute
static bool s_set_unit_oz;            // weight unit g/oz
static int s_set_stop_delay_s = 8;    // espresso stop delay s
static int s_set_remind_tenths = 300; // reminder weight, 0 = off
static bool s_set_pour_preweigh;      // pour-over dose weighing first
static bool s_set_long_ok_return = true;
static bool s_set_idle_return = true; // idle 60 s back to brew page
static int s_pour_dose_tenths = 150;
static int s_pour_ratio_tenths = 150; // 1:15.0
static bool s_remind_fired;
static int32_t s_peak_flow_tenths;
static bool s_mk_from_dot;            // scan entered from DOT
static bool s_mk_return_home;         // scan entered from CERA+ menu
static char s_dot_toast[48];
static uint32_t s_dot_toast_until_ms;

// ---- CERA+ / 咖啡机控制 pages ----
typedef enum {
    MK_HEATING,      // 加热（真实水温 / 未连模拟）
    MK_STAGE,        // 预浸/暂停/萃取
    MK_DONE,         // 完成汇总
    MK_SCAN,         // 设备扫描
    MK_PROBE_CONFIRM, // 只读探针：连接前提示
    MK_PROBE,         // 只读探针：服务表/通知日志
    MK_CERA_HOME,     // 咖啡机控制主页
    MK_CERA_SETTINGS, // 萃取设置（到温倒计时/自动萃取/提前停）
    MK_CERA_CONFIRM,  // 空杯出水确认（防干烧）
} mk_page_t;

static bool s_on_make; // false: scale screens, true: CERA+/咖啡机
static mk_page_t s_mk_page;
static make_state_t s_make;
static int s_mk_scan_sel;   // 0 = 上次探针记录， 1.. = devices
static ble_diag_dev_t s_probe_dev;
static bool s_probe_have_dev;
static int s_probe_view;    // 0=服务表 1=通知日志
static int s_probe_page;
static uint32_t s_probe_seen_rev;
static probe_result_t s_probe_snap;
static bool s_probe_have_snap;
static char s_probe_lines[PROBE_MAX_LINES][PROBE_LINE_LEN];
static int s_probe_line_count;
static uint32_t s_mk_done_at_ms;
static bool s_mk_flash;        // target reached: flash the done card
static bool s_mk_auto_stopped; // done by target while machine connected
static void goto_menu(void);
static void goto_brew(brew_mode_t mode);
static void enter_cera(void);
static void apply_brightness(void);
static uint32_t s_last_ok_click_ms; // app-level double-click window
static volatile bool s_ok_held;
static volatile int64_t s_ok_press_us;
static volatile bool s_ok_long_fired;
static int32_t s_weight_tenths;
static int32_t s_flow_tenths;
static bool s_have_weight;
// v5.26 unified cup auto-zero lock, shared by every scale mode
// (espresso / pour-over / basic / CERA heating+direct+dispense):
// auto-zero fires once per cup cycle, then locks; adding items on
// top never re-zeroes. Re-arms when the cup is taken away (weight
// <= -20 g against the tared cup, seen in logic_task). Manual tare
// with a load on the scale also locks; manual tare of an (near-)
// empty scale unlocks so the next cup can auto-zero.
static bool s_cup_zero_locked;
// v5.33 hard gate: once brew target reached, NO automatic tare
// from any path until manual end/reset. Independent of phase/
// target_paused so navigation/resume cannot reopen auto-zero.
static bool s_target_no_auto_tare;
// v5.37 scale-side auto-zero compensation: the DOT itself zeroes
// on cup placement / at extraction end (no tare sent by us, pour
// still zeroed). When raw weight collapses to ~0 without our tare
// in a no-auto-zero context, keep the lost weight as a display
// offset so the reading does not zero. Any tare we send clears it.
static int32_t s_weight_offset_tenths;
static bool s_make_done_hold; // CERA done: keep reading until manual end
static int32_t s_prev_raw_tenths;
static uint32_t s_last_tare_ms;

// ---- CERA58 manual-control UI state ----
static int s_cera_sel;       // 0..5 home, 6..12 CERA+菜单 (one page, 7 items)
static int s_home_target_tenths = 360; // home 目标液重 (NVS)
static int s_cera_psel;      // 萃取设置 row 0..3
static bool s_cera_adjust;   // up/down adjusts instead of selecting
static int s_cera_temp_set = 92;  // 38..95
static int s_cera_flow_set = 8;   // 1..15
static int s_cera_extract_s = 22; // estimated extraction seconds
static bool s_cera_synced;        // adopted machine settings this session
static bool s_cera_disc_confirm;  // disconnect-while-running second press
// v5.10 auto-connect: entering CERA+ home starts scanning for the
// machine (Hi-t- advertisement) without a manual tap, and a dropped
// link reconnects while the home page is showing. A manual
// disconnect/cancel suppresses auto-connect until CERA+ is re-entered
// or 连接咖啡机 is tapped again, so the user can still disconnect.
static bool s_cera_auto_wanted;   // on CERA+ home: keep machine connected
static bool s_cera_auto_suppress; // manual disconnect/cancel wins
static uint32_t s_cera_auto_next_ms; // earliest next auto session
static int s_cera_auto_attempt_base; // attempts in finished sessions
static cera_link_state_t s_cera_auto_prev = CERA_LINK_IDLE;
static uint32_t s_diag_retry_ms;     // scan page diag-start throttle
// v5.10 last connected devices (NVS "lastdev"): scan page lists them
// in a top 上次连接 section, and auto-connect prefers them (CERA by
// direct address, DOT by scan preference in ble_scale.c).
typedef struct {
    bool valid;
    uint8_t addr[6];
    uint8_t addr_type;
    char name[24];
} last_dev_t;
static last_dev_t s_last_cera;
static last_dev_t s_last_dot;
static bool s_cera_auto_try_last = true; // next session: direct to last
static bool s_cera_connect_by_last;      // current session is by-last
static void nvs_save_lastdev(void);
static void last_dev_record_dot(const ble_scale_snapshot_t *snap);
static int s_dispense_target_g = 30;
static bool s_dispense_drain;     // confirm page is for 排水
static bool s_dispense_active;    // empty-cup/drain auto-stop armed
static uint32_t s_dispense_start_ms;
static bool s_dispense_use_weight;
static char s_toast[56];
static uint32_t s_toast_until_ms;
static bool s_heat_ready_beeped;
static bool s_auto_extract = true; // 加热完成自动萃取 (NVS, default on)
static int s_auto_countdown_s = 3; // 到温倒计时 0..10s, 0=直接萃取 (NVS)
static int s_early_stop_tenths;    // 提前停机量 0..50 (NVS, default 0)
static bool s_make_saw_running;   // machine seen running during make stage
static uint32_t s_make_idle_since_ms;

// Water-temperature samples for curves (1 per 500 ms, ~1 min).
#define TEMP_HIST_MAX 120
static int16_t s_temp_hist[TEMP_HIST_MAX];
static int s_temp_hist_n;
static uint32_t s_temp_hist_last_ms;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

// v5.26: scale counts as connected for status text when READY, or when
// weight frames are actually streaming on a connected link (real DOT
// left CRC=0x0000, so READY lagged behind working readings/battery and
// the espresso page kept showing 连接中/请打开泰摩秤).
static bool scale_ready_snap(const ble_scale_snapshot_t *snap, uint32_t now)
{
    if (snap->status == BLE_SCALE_READY) return true;
    return snap->status == BLE_SCALE_CONNECTED && snap->scale.have_weight &&
           snap->scale.frames_ok > 0 &&
           now - snap->scale.last_frame_ms < 2000;
}

static void toast(const char *text)
{
    snprintf(s_toast, sizeof(s_toast), "%s", text);
    s_toast_until_ms = now_ms() + 3500;
}

static void set_text_if_changed(lv_obj_t *label, const char *text)
{
    const char *cur = lv_label_get_text(label);
    if (!cur || strcmp(cur, text) != 0) lv_label_set_text(label, text);
}

// LVGL style setters invalidate unconditionally (no equality check),
// so calling them every 100 ms tick repaints whole cards at 10 fps on
// a single-buffered panel -> visible flicker/tearing. Cache last value
// per (object, part, property) and only set on change.
typedef struct {
    lv_obj_t *obj;
    int part;
    int prop; // 0 bg, 1 text color, 2 border color, 3 border width,
              // 4 font, 5 text align
    uint32_t value;
    const void *ptr;
} style_cache_t;
static style_cache_t s_style_cache[96];
static bool style_changed(lv_obj_t *obj, int part, int prop,
                          uint32_t value, const void *ptr)
{
    style_cache_t *empty = NULL;
    for (size_t i = 0; i < sizeof(s_style_cache) / sizeof(s_style_cache[0]); i++) {
        style_cache_t *e = &s_style_cache[i];
        if (e->obj == obj && e->part == part && e->prop == prop) {
            if (e->value == value && e->ptr == ptr) return false;
            e->value = value;
            e->ptr = ptr;
            return true;
        }
        if (!e->obj && !empty) empty = e;
    }
    if (empty) {
        empty->obj = obj;
        empty->part = part;
        empty->prop = prop;
        empty->value = value;
        empty->ptr = ptr;
    }
    return true;
}
static void set_bg_g(lv_obj_t *obj, uint32_t color, int part)
{
    if (style_changed(obj, part, 0, color, NULL))
        lv_obj_set_style_bg_color(obj, lv_color_hex(color), part);
}
static void set_text_color_g(lv_obj_t *obj, uint32_t color)
{
    if (style_changed(obj, 0, 1, color, NULL))
        lv_obj_set_style_text_color(obj, lv_color_hex(color), 0);
}
static void set_font_g(lv_obj_t *obj, const lv_font_t *font)
{
    if (style_changed(obj, 0, 4, 0, font))
        lv_obj_set_style_text_font(obj, font, 0);
}
static void set_align_g(lv_obj_t *obj, lv_text_align_t align)
{
    if (style_changed(obj, 0, 5, (uint32_t)align, NULL))
        lv_obj_set_style_text_align(obj, align, 0);
}

static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font,
                            uint32_t color, lv_text_align_t align)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_text_align(l, align, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
    lv_label_set_text(l, ""); // never show LVGL's default "Text"
    return l;
}

// Solid deep-navy background on every screen (no gradient).
static void set_screen_bg(lv_obj_t *scr)
{
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
}

static void apply_brightness(void)
{
    static const uint8_t pct[6] = { 0, 30, 45, 60, 75, 90 };
    int b = s_set_brightness;
    if (b < 1) b = 1;
    if (b > 5) b = 5;
    bsp_display_backlight(pct[b]);
}

static lv_obj_t *make_card(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *c = lv_obj_create(parent);
    lv_obj_set_size(c, w, h);
    lv_obj_set_pos(c, x, y);
    lv_obj_set_style_bg_color(c, lv_color_hex(COL_CARD), 0);
    lv_obj_set_style_border_width(c, 0, 0);
    lv_obj_set_style_radius(c, 12, 0);
    lv_obj_set_style_pad_all(c, 0, 0);
    lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    return c;
}

// Key hints in COL_HINT for contrast on navy. Never use LVGL
// transform_scale for smaller text (v4.6-v5.5 key starvation).
static void style_hint(lv_obj_t *label)
{
    lv_obj_set_style_text_color(label, lv_color_hex(COL_HINT), 0);
}

// Selection-cursor / pill motion: 150 ms ease-out (v4.6).
static void anim_exec_x(void *obj, int32_t v) { lv_obj_set_x(obj, v); }
static void anim_exec_y(void *obj, int32_t v) { lv_obj_set_y(obj, v); }
static void anim_exec_w(void *obj, int32_t v) { lv_obj_set_width(obj, v); }
static void anim_exec_h(void *obj, int32_t v) { lv_obj_set_height(obj, v); }
static void anim_exec_opa(void *obj, int32_t v)
{
    lv_obj_set_style_opa(obj, (lv_opa_t)v, 0);
}
static void anim_to(lv_obj_t *obj, lv_anim_exec_xcb_t exec, int32_t from,
                    int32_t to)
{
    // v4.8: animations disabled while diagnosing dead keys on device
    // (v4.6/v4.7). Apply the final value instantly; no lv_anim timers.
    (void)from;
    exec(obj, to);
}

// ---- formatting helpers (no float) ----
static void fmt_tenths(char *buf, size_t cap, int32_t tenths)
{
    int32_t whole = tenths / 10, frac = tenths % 10;
    if (frac < 0) frac = -frac;
    if (tenths < 0 && whole == 0) snprintf(buf, cap, "-0.%ld", (long)frac);
    else snprintf(buf, cap, "%ld.%ld", (long)whole, (long)frac);
}

static void fmt_time(char *buf, size_t cap, uint32_t ms)
{
    uint32_t s = ms / 1000;
    snprintf(buf, cap, "%lu:%02lu", (unsigned long)(s / 60),
             (unsigned long)(s % 60));
}

// Video timer format MM:SS.s (orange, tenths ticking).
static void fmt_time_tenths(char *buf, size_t cap, uint32_t ms)
{
    uint32_t s = ms / 1000;
    snprintf(buf, cap, "%02lu:%02lu.%lu", (unsigned long)(s / 60),
             (unsigned long)(s % 60),
             (unsigned long)((ms % 1000) / 100));
}

// Width of a big-number string in Montserrat 48 (for small-unit placement).
static int big_number_width(const char *text)
{
    int w = 0;
    for (const char *p = text; *p; p++)
        w += lv_font_get_glyph_width(&lv_font_montserrat_48,
                                     (uint32_t)(uint8_t)*p, 0);
    return w;
}

// ============================================================ DOT screens
static lv_obj_t *s_scr_scale, *s_scr_make, *s_scr_boot;
static lv_obj_t *s_boot_diag;
static lv_obj_t *s_status_dot, *s_status_label, *s_batt_label;
static lv_obj_t *s_top_title, *s_top_dot, *s_remind_pill, *s_remind_label;
static lv_obj_t *s_brew_group, *s_list_group;
static lv_obj_t *s_main_title, *s_main_value, *s_main_unit, *s_main_sub;
static lv_obj_t *s_flow_value, *s_flow_unit, *s_timer_label;
static lv_obj_t *s_chart_card, *s_chart, *s_chart_title, *s_chart_note;
static lv_obj_t *s_chart_y[3], *s_chart_x[3]; // v5.31 axis reference labels
static lv_chart_series_t *s_ser_weight, *s_ser_flow;
static lv_obj_t *s_flow_dot; // bright endpoint of the flow curve
static lv_obj_t *s_flowbar_card, *s_flow_bar, *s_flowbar_note;
static lv_obj_t *s_timer_btn_label;
static lv_obj_t *s_list_title, *s_list_sub;
#define DOT_ROWS 7
static lv_obj_t *s_dot_row[DOT_ROWS], *s_dot_row_icon[DOT_ROWS],
                *s_dot_row_l[DOT_ROWS], *s_dot_row_r[DOT_ROWS],
                *s_dot_row_chev[DOT_ROWS];
static lv_obj_t *s_hint_label, *s_diag_label, *s_hold_label;
static uint16_t s_chart_drawn_count;
static brew_phase_t s_chart_drawn_phase;
static bool s_chart_drawn_review;
static int32_t s_chart_drawn_peak;

// "本机 85%" / "本机 --" for the Passport's own battery.
static void passport_batt_text(char *buf, size_t cap)
{
    if (s_passport_soc >= 0)
        snprintf(buf, cap, "本机%d%%", s_passport_soc);
    else
        snprintf(buf, cap, "本机--");
}

static void build_status_pill(lv_obj_t *scr, lv_obj_t **dot,
                              lv_obj_t **label, lv_obj_t **batt,
                              const char *prefix)
{
    lv_obj_t *pill = make_card(scr, 16, 4, 208, 22);
    lv_obj_set_style_radius(pill, 11, 0);
    *dot = lv_obj_create(pill);
    lv_obj_set_size(*dot, 8, 8);
    lv_obj_set_pos(*dot, 10, 7);
    lv_obj_set_style_radius(*dot, 4, 0);
    lv_obj_set_style_border_width(*dot, 0, 0);
    lv_obj_set_style_bg_color(*dot, lv_color_hex(COL_DIM), 0);
    lv_obj_clear_flag(*dot, LV_OBJ_FLAG_SCROLLABLE);
    *label = make_label(pill, FONT_CN14, COL_INK, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_pos(*label, 24, 3);
    lv_label_set_text(*label, prefix);
    *batt = make_label(pill, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(*batt, 124);
    lv_obj_set_pos(*batt, 76, 3);
    lv_label_set_text(*batt, "咖啡-- 本机--");
}

static lv_obj_t *build_seg(lv_obj_t *scr, int selected, lv_obj_t **pill_out,
                           lv_obj_t *labels[4])
{
    lv_obj_t *seg = lv_obj_create(scr);
    lv_obj_set_size(seg, 208, 32);
    lv_obj_set_pos(seg, 16, 32);
    lv_obj_set_style_bg_color(seg, lv_color_hex(COL_SEG), 0);
    lv_obj_set_style_border_width(seg, 0, 0);
    lv_obj_set_style_radius(seg, 16, 0);
    lv_obj_set_style_pad_all(seg, 0, 0);
    lv_obj_clear_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *pill = lv_obj_create(seg);
    lv_obj_set_size(pill, 46, 26);
    lv_obj_set_pos(pill, 3 + selected * 52, 3);
    lv_obj_set_style_bg_color(pill, lv_color_hex(COL_GOLD), 0);
    lv_obj_set_style_border_width(pill, 0, 0);
    lv_obj_set_style_radius(pill, 13, 0);
    lv_obj_clear_flag(pill, LV_OBJ_FLAG_SCROLLABLE);
    if (pill_out) *pill_out = pill;
    const char *names[4] = { "基本", "意式", "手冲", "CERA+" };
    for (int i = 0; i < 4; i++) {
        // Latin label in Montserrat so "CERA+" fits the 52 px segment.
        lv_obj_t *l = make_label(seg,
                                 i == 3 ? &lv_font_montserrat_14 : FONT_CN16,
                                 i == selected ? 0xFFFFFF : COL_DIM,
                                 LV_TEXT_ALIGN_CENTER);
        lv_obj_set_width(l, 52);
        lv_obj_set_pos(l, i * 52, i == 3 ? 8 : 5);
        lv_label_set_text(l, names[i]);
        if (labels) labels[i] = l;
    }
    return seg;
}

static void build_chart(lv_obj_t *card, int y, int h, lv_obj_t **chart,
                        lv_chart_series_t **ser_w, lv_chart_series_t **ser_f,
                        lv_chart_series_t **ser_t,
                        lv_chart_series_t **ser_ref)
{
    *chart = lv_chart_create(card);
    lv_obj_set_size(*chart, 192, h);
    lv_obj_set_pos(*chart, 8, y);
    lv_chart_set_type(*chart, LV_CHART_TYPE_LINE);
    lv_chart_set_div_line_count(*chart, 3, 0);
    lv_chart_set_point_count(*chart, 60);
    lv_obj_set_style_bg_opa(*chart, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(*chart, 0, LV_PART_MAIN);
    lv_obj_set_style_line_color(*chart, lv_color_hex(COL_GRID), LV_PART_MAIN);
    lv_obj_set_style_line_width(*chart, 2, LV_PART_ITEMS);
    lv_obj_set_style_bg_opa(*chart, LV_OPA_TRANSP, LV_PART_ITEMS);
    lv_obj_set_style_size(*chart, 0, 0, LV_PART_INDICATOR); // no dots
    if (ser_ref)
        *ser_ref = lv_chart_add_series(*chart, lv_color_hex(COL_YELLOW),
                                       LV_CHART_AXIS_PRIMARY_Y);
    *ser_w = lv_chart_add_series(*chart, lv_color_hex(COL_GREEN),
                                 LV_CHART_AXIS_PRIMARY_Y);
    *ser_f = lv_chart_add_series(*chart, lv_color_hex(COL_ORANGE),
                                 LV_CHART_AXIS_SECONDARY_Y);
    if (ser_t)
        *ser_t = lv_chart_add_series(*chart, lv_color_hex(COL_RED),
                                     LV_CHART_AXIS_SECONDARY_Y);
    lv_chart_set_axis_range(*chart, LV_CHART_AXIS_PRIMARY_Y, 0, 400);
    lv_chart_set_axis_range(*chart, LV_CHART_AXIS_SECONDARY_Y, 0, 100);
}

static void build_boot_ui(void)
{
    s_scr_boot = lv_obj_create(NULL);
    lv_obj_t *scr = s_scr_boot;
    set_screen_bg(scr);
    lv_obj_t *brand = make_label(scr, &lv_font_montserrat_36, 0xFFFFFF,
                                 LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(brand, 240);
    lv_obj_set_pos(brand, 0, 92);
    lv_label_set_text(brand, "TIMEMORE");
    lv_obj_t *dot = make_label(scr, &lv_font_montserrat_36, COL_YELLOW,
                               LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(dot, 240);
    lv_obj_set_pos(dot, 0, 140);
    lv_label_set_text(dot, "DOT");
    // Small line: TIMEMORE DOT × CERA+ -- letter-spaced small caps,
    // three tones (hint white / gold x / cyan), thin rule above.
    lv_obj_t *rule = lv_obj_create(scr);
    lv_obj_set_size(rule, 44, 1);
    lv_obj_set_pos(rule, 98, 192);
    lv_obj_set_style_bg_color(rule, lv_color_hex(COL_BLUE), 0);
    lv_obj_set_style_bg_opa(rule, LV_OPA_60, 0);
    lv_obj_set_style_border_width(rule, 0, 0);
    lv_obj_set_style_radius(rule, 0, 0);
    lv_obj_clear_flag(rule, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *sub = lv_obj_create(scr);
    lv_obj_set_size(sub, 240, 18);
    lv_obj_set_pos(sub, 0, 200);
    lv_obj_set_style_bg_opa(sub, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(sub, 0, 0);
    lv_obj_set_style_pad_all(sub, 0, 0);
    lv_obj_set_style_pad_column(sub, 9, 0);
    lv_obj_set_flex_flow(sub, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(sub, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(sub, LV_OBJ_FLAG_SCROLLABLE);
    const struct { const char *txt; const lv_font_t *font; uint32_t col; }
    parts[3] = {
        { "TIMEMORE DOT", &lv_font_montserrat_12, COL_HINT },
        { "×", FONT_CN14, COL_YELLOW },
        { "CERA+", &lv_font_montserrat_12, COL_BLUE },
    };
    for (int i = 0; i < 3; i++) {
        lv_obj_t *seg = make_label(sub, parts[i].font, parts[i].col,
                                   LV_TEXT_ALIGN_CENTER);
        lv_obj_set_style_text_letter_space(seg, 3, 0);
        lv_label_set_text(seg, parts[i].txt);
    }
    s_boot_diag = make_label(scr, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_boot_diag, 240);
    lv_obj_set_pos(s_boot_diag, 0, 292);
    style_hint(s_boot_diag);
    lv_obj_add_flag(s_boot_diag, LV_OBJ_FLAG_HIDDEN); // v5.7 diag line removed
    lv_label_set_text(s_boot_diag, "KEY NONE - raw0 ok0 mv-1");
}

// v5.6 boot watchdog: the boot page must never be a dead end. In
// v5.3 the only exits were the LVGL ui_tick timer (created after
// button/BLE init in app_main) and a key press; on device neither
// fired and the boot page stayed forever (no diag line either,
// proving ui_tick never ran). This esp_timer runs independently
// of LVGL timers, input and BLE: from 1.8 s on it checks every
// 400 ms and forces the brew page, retrying if the LVGL lock is
// busy, then stops itself.
static esp_timer_handle_t s_boot_watchdog;
static void boot_watchdog_cb(void *arg)
{
    (void)arg;
    if (s_dot_page != DOT_BOOT) {
        if (s_boot_watchdog) esp_timer_stop(s_boot_watchdog);
        return;
    }
    // Let the normal 1.6 s boot page run first; only force after.
    if ((uint32_t)(esp_timer_get_time() / 1000) < s_boot_until_ms + 200)
        return;
    ESP_LOGW(TAG, "boot watchdog: forcing brew page (raw=%lu ok=%lu)",
             (unsigned long)s_key_raw_count,
             (unsigned long)s_key_handled_count);
    if (bsp_lvgl_lock(200)) {
        s_dot_page = DOT_BREW;
        lv_screen_load(s_scr_scale);
        bsp_lvgl_unlock();
        if (s_boot_watchdog) esp_timer_stop(s_boot_watchdog);
        ESP_LOGI(TAG, "boot watchdog: brew page loaded");
    } else {
        ESP_LOGW(TAG, "boot watchdog: LVGL lock busy, retrying");
    }
}
static void boot_watchdog_start(void)
{
    const esp_timer_create_args_t args = {
        .callback = boot_watchdog_cb,
        .name = "boot_wd",
    };
    if (esp_timer_create(&args, &s_boot_watchdog) == ESP_OK) {
        esp_timer_start_periodic(s_boot_watchdog, 400 * 1000);
        ESP_LOGI(TAG, "boot watchdog armed");
    } else {
        ESP_LOGE(TAG, "boot watchdog create failed");
    }
}

static lv_obj_t *make_group(lv_obj_t *scr)
{
    lv_obj_t *g = lv_obj_create(scr);
    lv_obj_set_size(g, 240, 272);
    lv_obj_set_pos(g, 0, 0);
    lv_obj_set_style_bg_opa(g, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g, 0, 0);
    lv_obj_set_style_pad_all(g, 0, 0);
    lv_obj_clear_flag(g, LV_OBJ_FLAG_SCROLLABLE);
    return g;
}

static void build_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    s_scr_scale = scr;
    set_screen_bg(scr);

    // Top bar: mode title left, green reminder pill right (video).
    s_top_dot = lv_obj_create(scr);
    lv_obj_set_size(s_top_dot, 8, 8);
    lv_obj_set_pos(s_top_dot, 14, 12);
    lv_obj_set_style_radius(s_top_dot, 4, 0);
    lv_obj_set_style_border_width(s_top_dot, 0, 0);
    lv_obj_set_style_bg_color(s_top_dot, lv_color_hex(COL_GREEN), 0);
    lv_obj_clear_flag(s_top_dot, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_top_dot, LV_OBJ_FLAG_HIDDEN);
    s_top_title = make_label(scr, FONT_CN16, COL_INK, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_top_title, 120);
    lv_obj_set_pos(s_top_title, 14, 7);
    lv_label_set_text(s_top_title, "意式模式");
    s_remind_pill = make_card(scr, 132, 5, 94, 24);
    lv_obj_set_style_radius(s_remind_pill, 12, 0);
    lv_obj_set_style_bg_color(s_remind_pill, lv_color_hex(0x0E2E1E), 0);
    lv_obj_set_style_border_width(s_remind_pill, 1, 0);
    lv_obj_set_style_border_color(s_remind_pill, lv_color_hex(COL_GREEN), 0);
    lv_obj_t *bell = lv_obj_create(s_remind_pill);
    lv_obj_set_size(bell, 8, 8);
    lv_obj_set_pos(bell, 9, 8);
    lv_obj_set_style_radius(bell, 4, 0);
    lv_obj_set_style_border_width(bell, 0, 0);
    lv_obj_set_style_bg_color(bell, lv_color_hex(COL_GREEN), 0);
    lv_obj_clear_flag(bell, LV_OBJ_FLAG_SCROLLABLE);
    s_remind_label = make_label(s_remind_pill, FONT_CN14, COL_GREEN,
                                LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_remind_label, 72);
    lv_obj_set_pos(s_remind_label, 22, 3);
    lv_label_set_text(s_remind_label, "提醒 30.0g");

    // Status line: scale link left, battery right.
    s_status_dot = lv_obj_create(scr);
    lv_obj_set_size(s_status_dot, 7, 7);
    lv_obj_set_pos(s_status_dot, 14, 36);
    lv_obj_set_style_radius(s_status_dot, 4, 0);
    lv_obj_set_style_border_width(s_status_dot, 0, 0);
    lv_obj_set_style_bg_color(s_status_dot, lv_color_hex(COL_ORANGE), 0);
    lv_obj_clear_flag(s_status_dot, LV_OBJ_FLAG_SCROLLABLE);
    s_status_label = make_label(scr, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_status_label, 110);
    lv_obj_set_pos(s_status_label, 26, 31);
    lv_label_set_text(s_status_label, "秤连接中");
    s_batt_label = make_label(scr, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_batt_label, 122);
    lv_obj_set_pos(s_batt_label, 104, 31);
    lv_label_set_text(s_batt_label, "秤-- 本机--");

    // ---- brew page group ----
    s_brew_group = make_group(scr);
    s_main_title = make_label(s_brew_group, FONT_CN14, COL_DIM,
                              LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_main_title, 90);
    lv_obj_set_pos(s_main_title, 16, 52);
    lv_label_set_text(s_main_title, "液重");
    // Huge white weight (Montserrat 48 scaled up), unit beside it.
    s_main_value = make_label(s_brew_group, &lv_font_montserrat_48,
                              COL_INK, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_main_value, 170);
    lv_obj_set_pos(s_main_value, 12, 66);
    lv_label_set_text(s_main_value, "0.0");
    s_main_unit = make_label(s_brew_group, &lv_font_montserrat_20, COL_DIM,
                             LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_main_unit, 40);
    lv_obj_set_pos(s_main_unit, 128, 86);
    lv_label_set_text(s_main_unit, "g");
    // Flow readout on the right (colour: high green, low orange).
    s_flow_value = make_label(s_brew_group, &lv_font_montserrat_28,
                              COL_INK, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_flow_value, 62);
    lv_obj_set_pos(s_flow_value, 166, 66);
    lv_label_set_text(s_flow_value, "0.0");
    s_flow_unit = make_label(s_brew_group, FONT_CN14, COL_DIM,
                             LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_flow_unit, 62);
    lv_obj_set_pos(s_flow_unit, 166, 98);
    lv_label_set_text(s_flow_unit, "流速 g/s");
    // Orange timer MM:SS.s.
    s_timer_label = make_label(s_brew_group, &lv_font_montserrat_36,
                               COL_ORANGE, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_timer_label, 170);
    lv_obj_set_pos(s_timer_label, 14, 124);
    lv_label_set_text(s_timer_label, "00:00.0");
    s_main_sub = make_label(s_brew_group, FONT_CN14, COL_DIM,
                            LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_main_sub, 212);
    lv_obj_set_pos(s_main_sub, 14, 164);
    lv_label_set_text(s_main_sub, "放稳空杯·自动去皮");

    // Flow-curve card (bottom third): peak label + green line + dot.
    s_chart_card = make_card(s_brew_group, 12, 186, 216, 80);
    s_chart_title = make_label(s_chart_card, FONT_CN14, COL_DIM,
                               LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_chart_title, 110);
    lv_obj_set_pos(s_chart_title, 10, 4);
    lv_label_set_text(s_chart_title, "流速曲线");
    s_chart_note = make_label(s_chart_card, FONT_CN14, COL_GREEN,
                              LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_chart_note, 100);
    lv_obj_set_pos(s_chart_note, 106, 4);
    lv_label_set_text(s_chart_note, "峰值 0.0 g/s");
    build_chart(s_chart_card, 24, 38, &s_chart, &s_ser_weight, &s_ser_flow,
                NULL, NULL);
    // v5.31 reference axes: Y = flow g/s (top/mid/0) on the left,
    // X = elapsed seconds (0/mid/end) under the curve, small dim text.
    lv_obj_set_size(s_chart, 174, 38);
    lv_obj_set_pos(s_chart, 34, 24);
    {
        const char *yt[3] = { "3.0", "1.5", "0" };
        const int yy[3] = { 20, 37, 52 };
        for (int i = 0; i < 3; i++) {
            s_chart_y[i] = make_label(s_chart_card, &lv_font_montserrat_12,
                                      COL_DIM, LV_TEXT_ALIGN_RIGHT);
            lv_obj_set_width(s_chart_y[i], 30);
            lv_obj_set_pos(s_chart_y[i], 0, yy[i]);
            lv_label_set_text(s_chart_y[i], yt[i]);
        }
        const char *xt[3] = { "0s", "", "" };
        const int xx[3] = { 34, 99, 164 };
        const lv_text_align_t xa[3] = { LV_TEXT_ALIGN_LEFT,
                                        LV_TEXT_ALIGN_CENTER,
                                        LV_TEXT_ALIGN_RIGHT };
        for (int i = 0; i < 3; i++) {
            s_chart_x[i] = make_label(s_chart_card, &lv_font_montserrat_12,
                                      COL_DIM, xa[i]);
            lv_obj_set_width(s_chart_x[i], 44);
            lv_obj_set_pos(s_chart_x[i], xx[i], 64);
            lv_label_set_text(s_chart_x[i], xt[i]);
        }
    }
    // Only the flow series (green) is drawn on the DOT page.
    lv_chart_set_series_color(s_chart, s_ser_weight,
                              lv_color_hex(COL_GREEN));
    lv_chart_set_series_color(s_chart, s_ser_flow, lv_color_hex(COL_CARD));
    s_flow_dot = lv_obj_create(s_chart_card);
    lv_obj_set_size(s_flow_dot, 8, 8);
    lv_obj_set_pos(s_flow_dot, 30, 58);
    lv_obj_set_style_radius(s_flow_dot, 4, 0);
    lv_obj_set_style_border_width(s_flow_dot, 0, 0);
    lv_obj_set_style_bg_color(s_flow_dot, lv_color_hex(COL_GREEN), 0);
    lv_obj_clear_flag(s_flow_dot, LV_OBJ_FLAG_SCROLLABLE);

    // Basic mode bottom card: flow bar + keycap buttons.
    s_flowbar_card = make_card(s_brew_group, 12, 186, 216, 80);
    s_flowbar_note = make_label(s_flowbar_card, FONT_CN14, COL_DIM,
                                LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_flowbar_note, 216);
    lv_obj_set_pos(s_flowbar_note, 0, 6);
    lv_label_set_text(s_flowbar_note, "请打开泰摩秤，正在自动连接");
    s_flow_bar = lv_bar_create(s_flowbar_card);
    lv_obj_set_size(s_flow_bar, 192, 10);
    lv_obj_set_pos(s_flow_bar, 12, 28);
    lv_bar_set_range(s_flow_bar, 0, 50); // 0..5.0 g/s
    lv_bar_set_value(s_flow_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_flow_bar, lv_color_hex(COL_SEG), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_flow_bar, lv_color_hex(COL_ORANGE),
                              LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_flow_bar, 5, LV_PART_MAIN);
    lv_obj_set_style_radius(s_flow_bar, 5, LV_PART_INDICATOR);
    lv_obj_add_flag(s_flow_bar, LV_OBJ_FLAG_HIDDEN);
    const char *btns[2] = { "去皮 ●", "计时 ▲" };
    for (int i = 0; i < 2; i++) {
        lv_obj_t *b = make_card(s_flowbar_card, 12 + i * 102, 46, 94, 26);
        lv_obj_set_style_radius(b, 13, 0);
        lv_obj_set_style_bg_color(b,
            lv_color_hex(i == 0 ? COL_GOLD : COL_CARD2), 0);
        if (i == 1) {
            lv_obj_set_style_border_width(b, 1, 0);
            lv_obj_set_style_border_color(b, lv_color_hex(COL_BLUE), 0);
        }
        lv_obj_t *l = make_label(b, FONT_CN14,
                                 i == 0 ? 0xFFFFFF : COL_BLUE,
                                 LV_TEXT_ALIGN_CENTER);
        lv_obj_set_width(l, 94);
        lv_obj_set_pos(l, 0, 5);
        lv_label_set_text(l, btns[i]);
        if (i == 1) s_timer_btn_label = l;
    }

    // ---- list group (menu / settings) ----
    s_list_group = make_group(scr);
    s_list_title = make_label(s_list_group, FONT_CN16, COL_INK,
                              LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_list_title, 150);
    lv_obj_set_pos(s_list_title, 16, 8);
    lv_label_set_text(s_list_title, "冲煮菜单");
    s_list_sub = make_label(s_list_group, FONT_CN14, COL_DIM,
                            LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_list_sub, 90);
    lv_obj_set_pos(s_list_sub, 136, 10);
    lv_label_set_text(s_list_sub, "");
    lv_obj_t *underline = lv_obj_create(s_list_group);
    lv_obj_set_size(underline, 64, 3);
    lv_obj_set_pos(underline, 16, 34);
    lv_obj_set_style_radius(underline, 2, 0);
    lv_obj_set_style_border_width(underline, 0, 0);
    lv_obj_set_style_bg_color(underline, lv_color_hex(COL_BLUE), 0);
    lv_obj_clear_flag(underline, LV_OBJ_FLAG_SCROLLABLE);
    for (int i = 0; i < DOT_ROWS; i++) {
        s_dot_row[i] = make_card(s_list_group, 12, 42 + i * 32, 216, 29);
        lv_obj_set_style_radius(s_dot_row[i], 8, 0);
        s_dot_row_icon[i] = lv_obj_create(s_dot_row[i]);
        lv_obj_set_size(s_dot_row_icon[i], 3, 16);
        lv_obj_set_pos(s_dot_row_icon[i], 10, 6);
        lv_obj_set_style_radius(s_dot_row_icon[i], 2, 0);
        lv_obj_set_style_border_width(s_dot_row_icon[i], 0, 0);
        lv_obj_set_style_bg_color(s_dot_row_icon[i],
                                  lv_color_hex(COL_BLUE), 0);
        lv_obj_clear_flag(s_dot_row_icon[i], LV_OBJ_FLAG_SCROLLABLE);
        s_dot_row_l[i] = make_label(s_dot_row[i], FONT_CN16, COL_INK,
                                    LV_TEXT_ALIGN_LEFT);
        lv_obj_set_width(s_dot_row_l[i], 118);
        lv_obj_set_pos(s_dot_row_l[i], 24, 5);
        s_dot_row_r[i] = make_label(s_dot_row[i], FONT_CN14, COL_DIM,
                                    LV_TEXT_ALIGN_RIGHT);
        lv_obj_set_width(s_dot_row_r[i], 72);
        lv_obj_set_pos(s_dot_row_r[i], 124, 6);
        s_dot_row_chev[i] = make_label(s_dot_row[i], &lv_font_montserrat_14,
                                       COL_DIM, LV_TEXT_ALIGN_RIGHT);
        lv_obj_set_width(s_dot_row_chev[i], 14);
        lv_obj_set_pos(s_dot_row_chev[i], 196, 7);
        lv_label_set_text(s_dot_row_chev[i], ">");
    }
    lv_obj_add_flag(s_list_group, LV_OBJ_FLAG_HIDDEN);

    // Keycap hint + v4.8 key-diagnosis line (kept on every page).
    s_hint_label = make_label(scr, FONT_CN14, COL_HINT, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_hint_label, 240);
    lv_obj_set_pos(s_hint_label, 0, 272);
    style_hint(s_hint_label);
    lv_label_set_text(s_hint_label, "[长按▼] 菜单");
    s_diag_label = make_label(scr, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_diag_label, 240);
    lv_obj_set_pos(s_diag_label, 0, 290);
    style_hint(s_diag_label);
    lv_obj_add_flag(s_diag_label, LV_OBJ_FLAG_HIDDEN); // v5.7 diag line removed
    lv_label_set_text(s_diag_label, "");
    s_hold_label = make_label(scr, FONT_CN16, COL_RED, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_hold_label, 220);
    lv_obj_set_pos(s_hold_label, 10, 126);
    lv_label_set_text(s_hold_label, "");
    lv_obj_add_flag(s_hold_label, LV_OBJ_FLAG_HIDDEN);
}

// Redraw chart from a brew curve (downsampled to <=60 points).
// Used by the history detail page (weight + flow).
static void draw_curve_on(lv_obj_t *chart, lv_chart_series_t *ser_w,
                          lv_chart_series_t *ser_f, const brew_curve_t *c)
{
    int32_t pts = c->count;
    if (pts < 2) {
        lv_chart_set_point_count(chart, 2);
        for (int i = 0; i < 2; i++) {
            lv_chart_set_series_value_by_id(chart, ser_w, i, 0);
            lv_chart_set_series_value_by_id(chart, ser_f, i, 0);
        }
        lv_chart_refresh(chart);
        return;
    }
    int32_t n = pts > 60 ? 60 : pts;
    lv_chart_set_point_count(chart, (uint32_t)n);
    int32_t maxw = 100;
    for (int32_t i = 0; i < pts; i++)
        if (c->weight_tenths[i] > maxw) maxw = c->weight_tenths[i];
    lv_chart_set_axis_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0,
                            maxw + maxw / 10 + 10);
    lv_chart_set_axis_range(chart, LV_CHART_AXIS_SECONDARY_Y, 0, 100);
    for (int32_t i = 0; i < n; i++) {
        int32_t idx = (i * (pts - 1)) / (n - 1);
        int32_t w = c->weight_tenths[idx];
        if (w < 0) w = 0;
        lv_chart_set_series_value_by_id(chart, ser_w, (uint32_t)i, w);
        lv_chart_set_series_value_by_id(chart, ser_f, (uint32_t)i,
                                        c->flow_tenths[idx]);
    }
    lv_chart_refresh(chart);
}

// DOT brew page flow curve: green line, peak-scaled, bright endpoint.
static void draw_flow_curve(const brew_curve_t *c, int32_t peak_tenths)
{
    int32_t pts = c->count;
    int32_t n = pts > 60 ? 60 : pts;
    if (n < 2) n = 2;
    // Round the Y axis up to a whole g/s so the reference labels
    // read cleanly (3.0/1.5/0, 5.0/2.5/0, ...), at least 3.0 g/s.
    int32_t axis_max = ((peak_tenths + 9) / 10) * 10;
    if (axis_max < 30) axis_max = 30;
    lv_chart_set_point_count(s_chart, (uint32_t)n);
    lv_chart_set_axis_range(s_chart, LV_CHART_AXIS_PRIMARY_Y, 0, axis_max);
    lv_chart_set_axis_range(s_chart, LV_CHART_AXIS_SECONDARY_Y, 0, axis_max);
    int32_t last_flow = 0;
    for (int32_t i = 0; i < n; i++) {
        int32_t f = 0;
        if (pts >= 2) {
            int32_t idx = (i * (pts - 1)) / (n - 1);
            f = c->flow_tenths[idx];
        }
        last_flow = f;
        lv_chart_set_series_value_by_id(s_chart, s_ser_weight, (uint32_t)i, f);
        lv_chart_set_series_value_by_id(s_chart, s_ser_flow, (uint32_t)i, 0);
    }
    lv_chart_refresh(s_chart);
    // v5.31 axis reference labels (only rewritten when they change).
    {
        char ab[16];
        fmt_tenths(ab, sizeof(ab), axis_max);
        set_text_if_changed(s_chart_y[0], ab);
        fmt_tenths(ab, sizeof(ab), axis_max / 2);
        set_text_if_changed(s_chart_y[1], ab);
        uint32_t dur_s = c->duration_ms / 1000;
        if (dur_s == 0 && pts > 1)
            dur_s = (uint32_t)(pts - 1) * BREW_SAMPLE_MS / 1000;
        if (dur_s > 0) {
            snprintf(ab, sizeof(ab), "%lus", (unsigned long)(dur_s / 2));
            set_text_if_changed(s_chart_x[1], ab);
            snprintf(ab, sizeof(ab), "%lus", (unsigned long)dur_s);
            set_text_if_changed(s_chart_x[2], ab);
        } else {
            set_text_if_changed(s_chart_x[1], "");
            set_text_if_changed(s_chart_x[2], "");
        }
    }
    int32_t fx = pts >= 2 ? 34 + 174 : 34;
    int32_t fy = 24 + 34 - (axis_max > 0 ? last_flow * 34 / axis_max : 0);
    if (fy < 24) fy = 24;
    if (fy > 58) fy = 58;
    lv_obj_set_pos(s_flow_dot, fx - 4, fy - 4);
}

static const char *phase_hint(const brew_state_t *b)
{
    if (s_review) return "[长按▲] 返回";
    if (b->phase == BREW_PHASE_PAUSED)
        return "[▲] 继续 [▼] 去皮 [长按▲] 归零";
    switch (b->mode) {
    case BREW_MODE_BASIC:
        return b->phase == BREW_PHASE_RUNNING
                   ? "[▲] 暂停 [▼] 去皮 [长按▼] 菜单"
                   : "[▲] 计时 [▼] 去皮 [长按▼] 菜单";
    case BREW_MODE_POUROVER:
        switch (b->phase) {
        case BREW_PHASE_SETUP:   return b->pour_vessel_tared ? "[●] 确定粉量 [▼] 去皮" : "[▼] 杯去皮 [长按▼] 菜单";
        case BREW_PHASE_ARMED:   return "注水自动开始 [▼] 去皮";
        case BREW_PHASE_RUNNING: return "[▲] 暂停 [●] 结束 [▼] 去皮";
        case BREW_PHASE_DONE:    return "[●] 重新开始 [▼] 去皮";
        default: break;
        }
        break;
    case BREW_MODE_ESPRESSO:
        switch (b->phase) {
        case BREW_PHASE_SETUP:   return "[▼] 去皮 [长按▼] 菜单";
        case BREW_PHASE_ARMED:   return "滴落自动计时 [▼] 去皮";
        case BREW_PHASE_RUNNING: return "[▲] 暂停 [●] 结束 [▼] 去皮";
        case BREW_PHASE_DONE:    return "[●] 重新开始 [▼] 去皮";
        default: break;
        }
        break;
    default: break;
    }
    return "";
}

static void __attribute__((unused)) key_diag_text(char *buf, size_t cap)
{
    static const char *btn_names[3] = { "UP", "DOWN", "OK" };
    static const char *ev_names[5] = { "PRESS", "CLICK", "DOUBLE", "LONG", "RELEASE" };
    const char *b = (s_key_last_btn >= 0 && s_key_last_btn < 3)
                        ? btn_names[s_key_last_btn] : "NONE";
    const char *e = (s_key_last_ev >= 0 && s_key_last_ev < 5)
                        ? ev_names[s_key_last_ev] : "-";
    snprintf(buf, cap, "KEY %s %s r%lu o%lu mv%d",
             b, e, (unsigned long)s_key_raw_count,
             (unsigned long)s_key_handled_count, (bsp_button_read_mv() / 100) * 100);
}

static int dot_list_count(dot_page_t page)
{
    switch (page) {
    case DOT_MENU: return 5;
    case DOT_SETTINGS: return 7;
    case DOT_SET_DISPLAY: return 3;
    case DOT_SET_BREW: return 5;
    case DOT_SET_POWER: return 4;
    case DOT_SET_CONNECT: return 4;
    default: return 0;
    }
}

// Fill list rows for menu/settings/records pages (instant highlight,
// no animation -- v4.8 key-diagnosis insurance).
static void dot_list_render(bool scale_ready)
{
    const char *left[DOT_ROWS] = { 0 };
    char right[DOT_ROWS][32];
    bool green_r[DOT_ROWS] = { 0 };
    bool chev[DOT_ROWS] = { 0 };
    const char *title = "";
    const char *sub = "";
    int count = dot_list_count(s_dot_page);
    char t[16];
    for (int i = 0; i < DOT_ROWS; i++) right[i][0] = '\0';

    switch (s_dot_page) {
    case DOT_MENU: {
        title = "冲煮菜单";
        // v5.13 order: CERA+ first, espresso second.
        const char *items[5] = { "CERA+控制", "意式", "手冲", "基本",
                                 "功能设置" };
        brew_mode_t modes[3] = { BREW_MODE_ESPRESSO, BREW_MODE_POUROVER,
                                 BREW_MODE_BASIC };
        for (int i = 0; i < 5; i++) {
            left[i] = items[i];
            chev[i] = true;
            if (i >= 1 && i <= 3 && s_brew.mode == modes[i - 1]) {
                snprintf(right[i], 32, "当前");
                green_r[i] = true;
            }
        }
        break;
    }
    case DOT_SETTINGS: {
        title = "功能设置";
        const char *items[7] = { "显示与声音", "称重与冲煮", "电源与操作",
                                 "连接与设备", "固件号", "作者",
                                 "返回菜单" };
        for (int i = 0; i < 7; i++) {
            left[i] = items[i];
            chev[i] = i < 4;
        }
        snprintf(right[4], 32, "%s", FW_VERSION);
        snprintf(right[5], 32, "咖啡山海");
        break;
    }
    case DOT_SET_DISPLAY:
        title = "显示与声音";
        left[0] = "亮度";
        snprintf(right[0], 32, "%d/5", s_set_brightness);
        left[1] = "提示音量";
        snprintf(right[1], 32, "%d/10", s_set_volume);
        left[2] = "返回菜单";
        break;
    case DOT_SET_BREW:
        title = "称重与冲煮";
        left[0] = "单位";
        snprintf(right[0], 32, "%s", s_set_unit_oz ? "oz" : "g");
        left[1] = "意式停止延时";
        snprintf(right[1], 32, "%d秒", s_set_stop_delay_s);
        left[2] = "提醒克重";
        if (s_set_remind_tenths > 0) {
            fmt_tenths(t, sizeof(t), s_set_remind_tenths);
            snprintf(right[2], 32, "%sg", t);
        } else {
            snprintf(right[2], 32, "关");
        }
        left[3] = "手冲前称重";
        snprintf(right[3], 32, "开");
        green_r[3] = true;
        left[4] = "返回菜单";
        break;
    case DOT_SET_POWER: {
        title = "电源与操作";
        sub = "长按●返回冲煮";
        left[0] = "本机电量";
        if (s_passport_soc >= 0)
            snprintf(right[0], 32, "%d%%", s_passport_soc);
        else
            snprintf(right[0], 32, "--");
        green_r[0] = s_passport_soc >= 0;
        left[1] = "长按●返回";
        snprintf(right[1], 32, "%s", s_set_long_ok_return ? "开" : "关");
        green_r[1] = s_set_long_ok_return;
        left[2] = "无操作返回";
        snprintf(right[2], 32, "%s", s_set_idle_return ? "开" : "关");
        green_r[2] = s_set_idle_return;
        left[3] = "返回菜单";
        break;
    }
    case DOT_SET_CONNECT: {
        title = "连接与设备";
        cera_snapshot_t cs;
        cera_snapshot(&cs);
        left[0] = "DOT秤";
        snprintf(right[0], 32, "%s", scale_ready ? "已连接" : "连接中");
        green_r[0] = scale_ready;
        left[1] = "CERA+咖啡机";
        snprintf(right[1], 32, "%s", cs.connected ? "已连接" : "未连接");
        green_r[1] = cs.connected;
        left[2] = "设备扫描";
        chev[2] = true;
        left[3] = "返回菜单";
        break;
    }
    default:
        break;
    }

    set_text_if_changed(s_list_title, title);
    set_text_if_changed(s_list_sub, sub);
    if (s_dot_sel >= count) s_dot_sel = count - 1;
    if (s_dot_sel < 0) s_dot_sel = 0;
    for (int i = 0; i < DOT_ROWS; i++) {
        if (i >= count || !left[i]) {
            lv_obj_add_flag(s_dot_row[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_clear_flag(s_dot_row[i], LV_OBJ_FLAG_HIDDEN);
        bool sel = i == s_dot_sel;
        bool adj = sel && s_dot_adjust;
        uint32_t bg = adj ? COL_YELLOW : sel ? COL_GOLD : COL_CARD;
        uint32_t fg = adj ? 0x0A1830 : 0xFFFFFF;
        set_bg_g(s_dot_row[i], bg, 0);
        set_bg_g(s_dot_row_icon[i], sel ? 0xFFFFFF : COL_BLUE, 0);
        set_text_if_changed(s_dot_row_l[i], left[i]);
        set_text_color_g(s_dot_row_l[i], fg);
        set_text_if_changed(s_dot_row_r[i], right[i]);
        set_text_color_g(s_dot_row_r[i],
                         adj ? 0x0A1830
                         : sel ? 0xDCE9FF
                         : green_r[i] ? COL_GREEN : COL_DIM);
        if (chev[i]) lv_obj_clear_flag(s_dot_row_chev[i], LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_dot_row_chev[i], LV_OBJ_FLAG_HIDDEN);
        set_text_color_g(s_dot_row_chev[i], sel ? fg : COL_DIM);
    }
}

static const char *dot_list_hint(void)
{
    if (s_dot_adjust) return "▲▼调整·●完成·长按▼返回";
    switch (s_dot_page) {
    case DOT_MENU: return "▲▼选择·●进入·长按▼返回";
    default: return "▲▼选择·●进入·长按▼返回";
    }
}

static void ui_tick(lv_timer_t *timer)
{
    (void)timer;
    if (s_on_make) return; // hidden screen: no refresh work
    char buf[128], buf2[128], tb[16];
    uint32_t now = now_ms();

    if (s_dot_page == DOT_BOOT) {
        if (now >= s_boot_until_ms) {
            s_dot_page = DOT_BREW;
            lv_screen_load(s_scr_scale); // hard switch, no fade (v4.8)
            ESP_LOGI(TAG, "boot page done (ui_tick), brew page loaded");
        }
        return;
    }
    // Idle return: menu/settings left alone go back to the brew page.
    if (s_set_idle_return && s_dot_page != DOT_BREW &&
        now - s_last_key_ms >= 60000) {
        s_dot_page = DOT_BREW;
        s_dot_adjust = false;
    }

    ble_scale_snapshot_t snap;
    ble_scale_snapshot(&snap);
    bool ready = scale_ready_snap(&snap, now);
    last_dev_record_dot(&snap); // v5.10 remember scale once READY
    bool list_page = s_dot_page != DOT_BREW;

    if (list_page) {
        lv_obj_add_flag(s_brew_group, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_list_group, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_top_title, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_top_dot, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_remind_pill, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_status_dot, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_status_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_batt_label, LV_OBJ_FLAG_HIDDEN);
        dot_list_render(ready);
    } else {
        lv_obj_clear_flag(s_brew_group, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_list_group, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_top_title, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_status_dot, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_status_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_batt_label, LV_OBJ_FLAG_HIDDEN);

        bool running = s_brew.phase == BREW_PHASE_RUNNING;
        const char *top = "基本模式";
        if (s_brew.mode == BREW_MODE_ESPRESSO)
            top = running ? "意式萃取中" : "意式模式";
        else if (s_brew.mode == BREW_MODE_POUROVER)
            top = running ? "手冲注水中" : "手冲模式";
        set_text_if_changed(s_top_title, top);
        if (running) {
            lv_obj_clear_flag(s_top_dot, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_pos(s_top_title, 27, 7);
        } else {
            lv_obj_add_flag(s_top_dot, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_pos(s_top_title, 14, 7);
        }
        set_text_color_g(s_top_title, running ? COL_GREEN : COL_INK);

        if (s_set_remind_tenths > 0 &&
            s_brew.mode != BREW_MODE_POUROVER) {
            lv_obj_clear_flag(s_remind_pill, LV_OBJ_FLAG_HIDDEN);
            fmt_tenths(tb, sizeof(tb), s_set_remind_tenths);
            snprintf(buf2, sizeof(buf2), "提醒 %sg", tb);
            set_text_if_changed(s_remind_label, buf2);
        } else {
            lv_obj_add_flag(s_remind_pill, LV_OBJ_FLAG_HIDDEN);
        }
        set_text_if_changed(s_status_label, ready ? "秤已连接"
                            : snap.status == BLE_SCALE_ERROR ? "秤重连中"
                                                             : "秤连接中");
        set_bg_g(s_status_dot, ready ? COL_GREEN : COL_ORANGE, 0);
        {
            char pb[16];
            passport_batt_text(pb, sizeof(pb));
            if (snap.scale.battery_percent != 0xFF)
                snprintf(buf, sizeof(buf), "秤%u%% %s",
                         snap.scale.battery_percent, pb);
            else
                snprintf(buf, sizeof(buf), "秤-- %s", pb);
        }
        set_text_if_changed(s_batt_label, buf);

        int32_t w = s_weight_tenths;
        uint32_t elapsed = brew_elapsed_ms(&s_brew, now);
        bool done = s_brew.phase == BREW_PHASE_DONE;
        const char *title = "重量";
        if (s_review)
            title = s_brew.last_done.mode == BREW_MODE_ESPRESSO ? "上次液重"
                                                                : "上次总水量";
        else if (s_brew.mode == BREW_MODE_ESPRESSO) title = "液重";
        else if (s_brew.mode == BREW_MODE_POUROVER)
            title = s_brew.phase == BREW_PHASE_SETUP ? (s_brew.pour_vessel_tared ? "粉量" : "杯重")
                    : done ? "总水量" : "注水量";
        set_text_if_changed(s_main_title, title);

        int32_t main_w;
        // v5.28: live weight even after DONE (reminder/manual end
        // must not freeze the reading); only review is historical.
        if (s_review) main_w = s_brew.last_done.final_weight_tenths;
        else main_w = w;
        if (!s_have_weight && !done && !s_review)
            set_text_if_changed(s_main_value, "--.-");
        else if (s_set_unit_oz) {
            fmt_tenths(buf, sizeof(buf),
                       (int32_t)((int64_t)main_w * 35274 / 1000000));
            set_text_if_changed(s_main_value, buf);
        } else {
            fmt_tenths(buf, sizeof(buf), main_w);
            set_text_if_changed(s_main_value, buf);
        }
        set_text_if_changed(s_main_unit,
                            snap.scale.overload ? "超载"
                            : s_set_unit_oz ? "oz" : "g");
        set_text_color_g(s_main_value,
                         snap.scale.overload ? COL_RED : COL_INK);
        {
            static int last_ux = -1, last_scale = -1;
            int bw = big_number_width(lv_label_get_text(s_main_value));
            int scale = bw > 0 ? 138 * 256 / bw : 330;
            if (scale > 330) scale = 330;
            if (scale < 200) scale = 200;
            if (scale != last_scale) {
                last_scale = scale;
            }
            int ux = 16 + bw + 4; // v5.6 no transform scale
            if (ux > 158) ux = 158;
            if (ux != last_ux) {
                last_ux = ux;
                lv_obj_set_pos(s_main_unit, ux, 86);
            }
        }

        int32_t flow = s_flow_tenths < 0 ? 0 : s_flow_tenths;
        fmt_tenths(buf, sizeof(buf), flow);
        set_text_if_changed(s_flow_value, buf);
        set_text_color_g(s_flow_value,
                         flow >= 10 ? COL_GREEN
                         : flow > 0 ? COL_ORANGE : COL_INK);
        fmt_time_tenths(buf, sizeof(buf),
                        s_review ? s_brew.last_done.duration_ms : elapsed);
        set_text_if_changed(s_timer_label, buf);

        // Sub line under the timer: guidance / summary per phase.
        if (s_dot_toast_until_ms > now) {
            set_text_if_changed(s_main_sub, s_dot_toast);
        } else if (!ready && !done && !s_review) {
            set_text_if_changed(s_main_sub, "请打开泰摩秤，正在自动连接");
        } else if (s_brew.mode == BREW_MODE_ESPRESSO) {
            if (done || s_review) {
                int32_t avg = s_review
                    ? (s_brew.last_done.duration_ms
                           ? (int32_t)(((int64_t)s_brew.last_done
                                            .final_weight_tenths * 1000) /
                                       (int64_t)s_brew.last_done.duration_ms)
                           : 0)
                    : brew_avg_flow_tenths(&s_brew);
                fmt_tenths(tb, sizeof(tb), avg);
                snprintf(buf2, sizeof(buf2), "完成·平均流速 %s g/s", tb);
                set_text_if_changed(s_main_sub, buf2);
            } else if (s_brew.phase == BREW_PHASE_SETUP) {
                set_text_if_changed(s_main_sub, "放稳空杯·自动去皮");
            } else if (s_brew.phase == BREW_PHASE_ARMED) {
                set_text_if_changed(s_main_sub, "滴落开始计时");
            } else if (s_set_remind_tenths > 0) {
                fmt_tenths(tb, sizeof(tb), s_set_remind_tenths);
                snprintf(buf2, sizeof(buf2), "目标 %sg·达量暂停计时", tb);
                set_text_if_changed(s_main_sub, buf2);
            } else {
                set_text_if_changed(s_main_sub, "萃取中·断流自动停止");
            }
        } else if (s_brew.mode == BREW_MODE_POUROVER) {
            int32_t dose = s_review ? s_brew.last_done.dose_tenths
                                    : s_brew.dose_tenths;
            if (dose <= 0) dose = s_pour_dose_tenths;
            int32_t ratio = 0;
            if (dose > 0 && main_w > 0) ratio = main_w * 10 / dose;
            char d[16], r[16];
            fmt_tenths(d, sizeof(d), dose);
            fmt_tenths(r, sizeof(r), ratio);
            if (done || s_review)
                snprintf(buf2, sizeof(buf2), "完成·粉量 %sg·粉水比 1:%s", d, r);
            else if (s_brew.phase == BREW_PHASE_SETUP)
                snprintf(buf2, sizeof(buf2), "%s",
                         s_brew.pour_vessel_tared
                             ? "加粉后·●确定粉量"
                             : "放杯·▼去皮");
            else
                snprintf(buf2, sizeof(buf2), "粉量 %sg·粉水比 1:%s·目标 %ldg",
                         d, r,
                         (long)(dose * s_pour_ratio_tenths / 100));
            set_text_if_changed(s_main_sub, buf2);
        } else {
            set_text_if_changed(s_main_sub,
                                running ? "计时中" : "基本称重·▼去皮");
        }

        bool show_chart = true; // v5.4: basic = espresso layout + curve
        if (show_chart) {
            lv_obj_clear_flag(s_chart_card, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_flowbar_card, LV_OBJ_FLAG_HIDDEN);
            const brew_curve_t *c = s_review ? &s_brew.last_done
                                             : &s_brew.curve;
            int32_t peak = s_peak_flow_tenths;
            if (done || s_review) {
                peak = 0;
                for (int32_t i = 0; i < c->count; i++)
                    if (c->flow_tenths[i] > peak) peak = c->flow_tenths[i];
            }
            fmt_tenths(tb, sizeof(tb), peak);
            snprintf(buf2, sizeof(buf2), "峰值 %s g/s", tb);
            set_text_if_changed(s_chart_note, buf2);
            if (c->count != s_chart_drawn_count ||
                s_brew.phase != s_chart_drawn_phase ||
                s_review != s_chart_drawn_review ||
                peak != s_chart_drawn_peak) {
                s_chart_drawn_count = c->count;
                s_chart_drawn_phase = s_brew.phase;
                s_chart_drawn_review = s_review;
                s_chart_drawn_peak = peak;
                draw_flow_curve(c, peak);
            }
        } else {
            lv_obj_add_flag(s_chart_card, LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(s_flowbar_card, LV_OBJ_FLAG_HIDDEN);
            set_text_if_changed(s_flowbar_note,
                ready ? "流速" : "请打开泰摩秤，正在自动连接");
            if (ready) lv_obj_clear_flag(s_flow_bar, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(s_flow_bar, LV_OBJ_FLAG_HIDDEN);
            int bar = flow > 50 ? 50 : flow;
            if (lv_bar_get_value(s_flow_bar) != bar)
                lv_bar_set_value(s_flow_bar, bar, LV_ANIM_OFF);
            set_text_if_changed(s_timer_btn_label,
                s_brew.phase == BREW_PHASE_RUNNING ? "暂停 ▲"
                : s_brew.phase == BREW_PHASE_PAUSED ? "继续 ▲"
                                                    : "计时 ▲");
        }
    }
    if (s_dot_toast_until_ms > now && list_page)
        set_text_if_changed(s_hint_label, s_dot_toast);
    else
        set_text_if_changed(s_hint_label,
                            list_page ? dot_list_hint()
                                      : phase_hint(&s_brew));

    // Hold-OK power-off (DOT brew page only; never in menu/CERA+).
    if (!list_page && s_ok_held && !s_ok_long_fired) {
        int64_t held_ms = (esp_timer_get_time() - s_ok_press_us) / 1000;
        if (held_ms >= 2000) {
            s_ok_long_fired = true;
            uint8_t frame[16];
            size_t n = tm_cmd_power_off(frame, sizeof(frame));
            bool sent = n && ble_scale_send(frame, n);
            ESP_LOGI(TAG, "hold OK: scale power off sent=%d", sent);
            lv_label_set_text(s_hold_label, sent ? "秤已关机" : "未连接");
            lv_obj_clear_flag(s_hold_label, LV_OBJ_FLAG_HIDDEN);
        } else if (held_ms >= 700) {
            snprintf(buf, sizeof(buf), "松手取消关机 %lld",
                     (long long)((2000 - held_ms + 999) / 1000));
            set_text_if_changed(s_hold_label, buf);
            lv_obj_clear_flag(s_hold_label, LV_OBJ_FLAG_HIDDEN);
        }
    } else if (!s_ok_held) {
        lv_obj_add_flag(s_hold_label, LV_OBJ_FLAG_HIDDEN);
    }
}

// ============================================================ CERA+/咖啡机 UI
#define MK_ROWS 8
#define MK_CARDS 10
static lv_obj_t *s_mk_status_dot, *s_mk_status_label, *s_mk_batt_label;
static lv_obj_t *s_mk_seg, *s_mk_underline;
static lv_obj_t *s_mk_title, *s_mk_sub;
static lv_obj_t *s_mk_row[MK_ROWS], *s_mk_row_l[MK_ROWS], *s_mk_row_r[MK_ROWS];
static lv_obj_t *s_mk_row_icon[MK_ROWS]; // cyan bar, same as DOT list rows
static lv_obj_t *s_mk_row_bar[MK_ROWS], *s_mk_row_knob[MK_ROWS];
static lv_obj_t *s_mk_card[MK_CARDS], *s_mk_card_t[MK_CARDS],
                *s_mk_card_v[MK_CARDS];
static lv_obj_t *s_mk_big_card, *s_mk_big_title, *s_mk_big_value,
                *s_mk_big_unit, *s_mk_big_sub, *s_mk_big_corner;
static lv_obj_t *s_mk_bar, *s_mk_banner, *s_mk_banner_label;
// Temperature bar card: measured value + 20..100 bar, red zone above 60.
static lv_obj_t *s_temp_card, *s_temp_title, *s_temp_value, *s_temp_bar,
                *s_temp_redzone, *s_temp_ticks;
static lv_obj_t *s_mk_chart_card, *s_mk_chart, *s_mk_chart_title,
                *s_mk_chart_note;
static lv_obj_t *s_mk_chart_yw, *s_mk_chart_yf, *s_mk_chart_x[3];
static lv_chart_series_t *s_mk_ser_ref, *s_mk_ser_w, *s_mk_ser_f,
                         *s_mk_ser_t;
static lv_obj_t *s_mk_hint, *s_mk_diag;
static lv_obj_t *s_cera_hero, *s_cera_hero_w, *s_cera_hero_u, *s_cera_hero_temp,
                *s_cera_hero_timer, *s_cera_hero_sub;
static lv_obj_t *s_cursor;        // animated selection frame (v4.6)
static lv_obj_t *s_cursor_target; // set by mk_tick render, NULL = none
#define PROBE_PAGE_LINES 10
static lv_obj_t *s_probe_card, *s_probe_line[PROBE_PAGE_LINES];
static uint16_t s_mk_chart_drawn;
static mk_page_t s_mk_chart_page;

typedef enum {
    ST_NORMAL = 0, // white card
    ST_SEL,        // selected: pale gold + gold border
    ST_ADJUST,     // adjusting: gold fill, white text
    ST_GOLD,       // primary button
    ST_RED,        // emergency stop
    ST_GREEN,
} mk_style_t;

static void style_card(lv_obj_t *card, lv_obj_t *l1, lv_obj_t *l2,
                       mk_style_t st)
{
    uint32_t bg = COL_CARD, fg = COL_INK, border = COL_BLUE;
    int bw = 0;
    switch (st) {
    case ST_SEL:    bg = COL_GOLD; fg = 0xFFFFFF; break; // blue bar
    case ST_ADJUST: bg = COL_YELLOW; fg = 0x0A1830; break;
    case ST_GOLD:   bg = COL_GOLD; fg = 0xFFFFFF; break;
    case ST_RED:    bg = COL_RED; fg = 0xFFFFFF; border = 0xFFFFFF; break;
    case ST_GREEN:  bg = COL_GREEN; fg = 0xFFFFFF; break;
    default: break;
    }
    set_bg_g(card, bg, 0);
    if (style_changed(card, 0, 3, (uint32_t)bw, NULL))
        lv_obj_set_style_border_width(card, bw, 0);
    if (style_changed(card, 0, 2, border, NULL))
        lv_obj_set_style_border_color(card, lv_color_hex(border), 0);
    if (l1) set_text_color_g(l1, fg);
    if (l2) set_text_color_g(l2,
        st == ST_NORMAL ? COL_DIM : st == ST_SEL ? 0xDCE9FF : fg);
}

// v5.2: legacy make pages share the deep-navy list layout: no
// segmented control, title at top, content shifted up 24 px.
static int mk_y_off(void)
{
    return (s_mk_page == MK_CERA_HOME || s_mk_page == MK_CERA_SETTINGS ||
            s_mk_page == MK_CERA_CONFIRM) ? 0 : -24;
}

static void mk_row_setup(int i, int y, int h)
{
    lv_obj_set_pos(s_mk_row[i], 16, y + mk_y_off());
    lv_obj_set_size(s_mk_row[i], 208, h);
    lv_obj_set_size(s_mk_row_icon[i], 3, h - 12 > 8 ? h - 12 : 8);
    lv_obj_set_pos(s_mk_row_icon[i], 10, 6);
    lv_obj_set_width(s_mk_row_l[i], 112);
    lv_obj_set_pos(s_mk_row_l[i], 24, (h - 18) / 2);
    set_align_g(s_mk_row_l[i], LV_TEXT_ALIGN_LEFT);
    set_font_g(s_mk_row_l[i], FONT_CN16);
    set_font_g(s_mk_row_r[i], FONT_CN14);
    lv_obj_set_width(s_mk_row_r[i], 118);
    lv_obj_set_pos(s_mk_row_r[i], 78, (h - 17) / 2);
    lv_obj_add_flag(s_mk_row_bar[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_mk_row_knob[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(s_mk_row[i], LV_OBJ_FLAG_HIDDEN);
}

static void mk_row_set(int i, const char *left, const char *right,
                       mk_style_t st)
{
    set_text_if_changed(s_mk_row_l[i], left);
    set_text_if_changed(s_mk_row_r[i], right);
    set_bg_g(s_mk_row_icon[i],
             st == ST_NORMAL ? COL_BLUE : 0xFFFFFF, 0);
    style_card(s_mk_row[i], s_mk_row_l[i], s_mk_row_r[i], st);
}

// Slider-style row: label | track+knob | value. frac 0..1000.
static void mk_slider_row(int i, int y, const char *label,
                          const char *value, int frac, mk_style_t st,
                          uint32_t color)
{
    mk_row_setup(i, y, 24);
    set_text_if_changed(s_mk_row_l[i], label);
    lv_obj_set_width(s_mk_row_l[i], 62);
    set_text_if_changed(s_mk_row_r[i], value);
    lv_obj_set_width(s_mk_row_r[i], 44);
    lv_obj_set_pos(s_mk_row_r[i], 156, 4);
    style_card(s_mk_row[i], s_mk_row_l[i], s_mk_row_r[i], st);
    lv_obj_t *bar = s_mk_row_bar[i];
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_pos(bar, 72, 8);
    lv_obj_set_size(bar, 78, 8);
    lv_bar_set_range(bar, 0, 1000);
    if (lv_bar_get_value(bar) != frac) lv_bar_set_value(bar, frac, LV_ANIM_OFF);
    set_bg_g(bar, COL_SEG, LV_PART_MAIN);
    set_bg_g(bar, color, LV_PART_INDICATOR);
    lv_obj_t *knob = s_mk_row_knob[i];
    lv_obj_clear_flag(knob, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_pos(knob, 72 + 78 * frac / 1000 - 6, 6);
    set_bg_g(knob, color, 0);
}

static void mk_card_setup(int i, int x, int y, int w, int h)
{
    lv_obj_set_pos(s_mk_card[i], x, y + mk_y_off());
    lv_obj_set_size(s_mk_card[i], w, h);
    lv_obj_set_width(s_mk_card_t[i], w);
    lv_obj_set_width(s_mk_card_v[i], w);
    lv_obj_clear_flag(s_mk_card[i], LV_OBJ_FLAG_HIDDEN);
}

// Two-line card (title over value); value NULL = single centred line.
static void mk_card_set(int i, const char *title, const char *value,
                        mk_style_t st)
{
    int h = lv_obj_get_height(s_mk_card[i]);
    set_text_if_changed(s_mk_card_t[i], title);
    if (value) {
        lv_obj_clear_flag(s_mk_card_v[i], LV_OBJ_FLAG_HIDDEN);
        set_text_if_changed(s_mk_card_v[i], value);
        // v5.12: title/value zones must not overlap (photo: 流速/
        // 剩余/水温 labels struck through values). Title top zone,
        // value bottom zone, 1px gap minimum.
        lv_obj_set_pos(s_mk_card_t[i], 0, 1);
        lv_obj_set_pos(s_mk_card_v[i], 0, h - 18);
        set_font_g(s_mk_card_t[i], FONT_CN14);
        set_font_g(s_mk_card_v[i], h >= 36 ? FONT_CN16 : FONT_CN14);
    } else {
        lv_obj_add_flag(s_mk_card_v[i], LV_OBJ_FLAG_HIDDEN);
        bool big = lv_obj_get_width(s_mk_card[i]) >= 100;
        lv_obj_set_pos(s_mk_card_t[i], 0, (h - (big ? 19 : 17)) / 2);
        set_font_g(s_mk_card_t[i], big ? FONT_CN16 : FONT_CN14);
    }
    style_card(s_mk_card[i], s_mk_card_t[i], value ? s_mk_card_v[i] : NULL,
               st);
    if (value && st == ST_NORMAL)
        set_text_color_g(s_mk_card_v[i], COL_INK);
}

static void mk_hide_all(void)
{
    for (int i = 0; i < MK_ROWS; i++)
        lv_obj_add_flag(s_mk_row[i], LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < MK_CARDS; i++)
        lv_obj_add_flag(s_mk_card[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_mk_big_card, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_mk_bar, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_mk_banner, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_temp_card, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_mk_chart_card, LV_OBJ_FLAG_HIDDEN);
    if (s_probe_card) lv_obj_add_flag(s_probe_card, LV_OBJ_FLAG_HIDDEN);
    if (s_cera_hero) lv_obj_add_flag(s_cera_hero, LV_OBJ_FLAG_HIDDEN);
}

// Default big-card layout (title / value / unit line), reset every tick
// so pages using the stacked layout do not leak into other pages.
static void mk_big_reset(void)
{
    lv_obj_set_size(s_mk_big_card, 208, 76);
    lv_obj_set_width(s_mk_big_title, 208);
    lv_obj_set_pos(s_mk_big_title, 0, 5);
    set_align_g(s_mk_big_title, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_pos(s_mk_big_value, 0, 20);
    lv_obj_set_width(s_mk_big_unit, 208);
    lv_obj_set_pos(s_mk_big_unit, 0, 62);
    set_align_g(s_mk_big_unit, LV_TEXT_ALIGN_CENTER);
    set_text_if_changed(s_mk_big_sub, "");
    set_text_if_changed(s_mk_big_corner, "");
    set_text_if_changed(s_mk_chart_note, "");
}

// Stacked big card: small title top-left, corner note top-right, large
// value with the small unit beside it, small sub line (target) below.
// Card becomes 208x80; caller positions it and may overlay the progress
// bar at its bottom edge.
static void mk_big_stacked(const char *title, const char *value,
                           const char *unit, const char *sub,
                           const char *corner, uint32_t value_color)
{
    lv_obj_set_size(s_mk_big_card, 208, 80);
    lv_obj_set_width(s_mk_big_title, 140);
    lv_obj_set_pos(s_mk_big_title, 14, 5);
    lv_obj_set_style_text_align(s_mk_big_title, LV_TEXT_ALIGN_LEFT, 0);
    set_text_if_changed(s_mk_big_title, title);
    set_text_if_changed(s_mk_big_corner, corner ? corner : "");
    lv_obj_set_pos(s_mk_big_value, 0, 14);
    set_text_if_changed(s_mk_big_value, value);
    lv_obj_set_style_text_color(s_mk_big_value, lv_color_hex(value_color), 0);
    lv_obj_set_width(s_mk_big_unit, 34);
    lv_obj_set_style_text_align(s_mk_big_unit, LV_TEXT_ALIGN_LEFT, 0);
    int ux = 104 + big_number_width(value) / 2 + 4;
    if (ux > 176) ux = 176;
    lv_obj_set_pos(s_mk_big_unit, ux, 36); // baseline-align with digits
    set_text_if_changed(s_mk_big_unit, unit);
    set_text_if_changed(s_mk_big_sub, sub ? sub : "");
}

static void banner_set(int y, int h, const char *text, uint32_t bg,
                       uint32_t fg)
{
    lv_obj_set_pos(s_mk_banner, 16, y);
    lv_obj_set_size(s_mk_banner, 208, h);
    lv_obj_set_style_bg_color(s_mk_banner, lv_color_hex(bg), 0);
    lv_obj_set_style_text_color(s_mk_banner_label, lv_color_hex(fg), 0);
    lv_obj_set_width(s_mk_banner_label, 196);
    lv_obj_set_pos(s_mk_banner_label, 6, h >= 40 ? (h - 34) / 2 : (h - 17) / 2);
    set_text_if_changed(s_mk_banner_label, text);
    lv_obj_clear_flag(s_mk_banner, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_mk_banner);
}

static void build_make_ui(void)
{
    s_scr_make = lv_obj_create(NULL);
    lv_obj_t *scr = s_scr_make;
    set_screen_bg(scr);

    build_status_pill(scr, &s_mk_status_dot, &s_mk_status_label,
                      &s_mk_batt_label, "秤连接中");
    s_mk_seg = build_seg(scr, 3, NULL, NULL);
    lv_obj_add_flag(s_mk_seg, LV_OBJ_FLAG_HIDDEN); // v5.2: no seg control
    s_mk_underline = lv_obj_create(scr);
    lv_obj_set_size(s_mk_underline, 64, 3);
    lv_obj_set_pos(s_mk_underline, 16, 52);
    lv_obj_set_style_radius(s_mk_underline, 2, 0);
    lv_obj_set_style_border_width(s_mk_underline, 0, 0);
    lv_obj_set_style_bg_color(s_mk_underline, lv_color_hex(COL_BLUE), 0);
    lv_obj_clear_flag(s_mk_underline, LV_OBJ_FLAG_SCROLLABLE);

    s_mk_title = make_label(scr, FONT_CN16, COL_INK, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_mk_title, 96);
    lv_obj_set_pos(s_mk_title, 18, 30);
    lv_label_set_text(s_mk_title, "CERA+");
    s_mk_sub = make_label(scr, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_mk_sub, 108);
    lv_obj_set_pos(s_mk_sub, 116, 32);
    lv_label_set_text(s_mk_sub, "");

    for (int i = 0; i < MK_ROWS; i++) {
        s_mk_row[i] = make_card(scr, 16, 94, 208, 32);
        lv_obj_set_style_radius(s_mk_row[i], 8, 0);
        s_mk_row_icon[i] = lv_obj_create(s_mk_row[i]);
        lv_obj_set_size(s_mk_row_icon[i], 3, 16);
        lv_obj_set_pos(s_mk_row_icon[i], 10, 6);
        lv_obj_set_style_radius(s_mk_row_icon[i], 2, 0);
        lv_obj_set_style_border_width(s_mk_row_icon[i], 0, 0);
        lv_obj_set_style_bg_color(s_mk_row_icon[i],
                                  lv_color_hex(COL_BLUE), 0);
        lv_obj_clear_flag(s_mk_row_icon[i], LV_OBJ_FLAG_SCROLLABLE);
        s_mk_row_l[i] = make_label(s_mk_row[i], FONT_CN16, COL_INK,
                                   LV_TEXT_ALIGN_LEFT);
        s_mk_row_r[i] = make_label(s_mk_row[i], FONT_CN14, COL_DIM,
                                   LV_TEXT_ALIGN_RIGHT);
        s_mk_row_bar[i] = lv_bar_create(s_mk_row[i]);
        lv_bar_set_range(s_mk_row_bar[i], 0, 1000);
        lv_obj_set_style_radius(s_mk_row_bar[i], 4, LV_PART_MAIN);
        lv_obj_set_style_radius(s_mk_row_bar[i], 4, LV_PART_INDICATOR);
        s_mk_row_knob[i] = lv_obj_create(s_mk_row[i]);
        lv_obj_set_size(s_mk_row_knob[i], 12, 12);
        lv_obj_set_style_radius(s_mk_row_knob[i], 6, 0);
        lv_obj_set_style_border_width(s_mk_row_knob[i], 2, 0);
        lv_obj_set_style_border_color(s_mk_row_knob[i],
                                      lv_color_hex(0xFFFFFF), 0);
        lv_obj_clear_flag(s_mk_row_knob[i], LV_OBJ_FLAG_SCROLLABLE);
    }
    for (int i = 0; i < MK_CARDS; i++) {
        s_mk_card[i] = make_card(scr, 16, 94, 100, 36);
        lv_obj_set_style_radius(s_mk_card[i], 10, 0);
        s_mk_card_t[i] = make_label(s_mk_card[i], FONT_CN14, COL_DIM,
                                    LV_TEXT_ALIGN_CENTER);
        s_mk_card_v[i] = make_label(s_mk_card[i], FONT_CN16, COL_INK,
                                    LV_TEXT_ALIGN_CENTER);
    }

    s_mk_big_card = make_card(scr, 16, 94, 208, 76);
    s_mk_big_title = make_label(s_mk_big_card, FONT_CN14, COL_DIM,
                                LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_mk_big_title, 208);
    lv_obj_set_pos(s_mk_big_title, 0, 5);
    s_mk_big_value = make_label(s_mk_big_card, &lv_font_montserrat_48,
                                COL_INK, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_mk_big_value, 208);
    lv_obj_set_pos(s_mk_big_value, 0, 20);
    s_mk_big_unit = make_label(s_mk_big_card, FONT_CN14, COL_DIM,
                               LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_mk_big_unit, 208);
    lv_obj_set_pos(s_mk_big_unit, 0, 62);
    // Stacked layout extras: small line under the value (e.g. target)
    // and a small corner note (e.g. progress %). Hidden unless set.
    s_mk_big_sub = make_label(s_mk_big_card, FONT_CN14, COL_DIM,
                              LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_mk_big_sub, 208);
    lv_obj_set_pos(s_mk_big_sub, 0, 62); // below 48px value (was 55: overlap)
    lv_label_set_text(s_mk_big_sub, "");
    s_mk_big_corner = make_label(s_mk_big_card, FONT_CN14, COL_ORANGE,
                                 LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_mk_big_corner, 64);
    lv_obj_set_pos(s_mk_big_corner, 132, 5);
    lv_label_set_text(s_mk_big_corner, "");

    s_mk_bar = lv_bar_create(scr);
    lv_obj_set_size(s_mk_bar, 188, 10);
    lv_obj_set_pos(s_mk_bar, 26, 182);
    lv_bar_set_range(s_mk_bar, 0, 100);
    lv_bar_set_value(s_mk_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_mk_bar, lv_color_hex(COL_SEG), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_mk_bar, lv_color_hex(COL_ORANGE),
                              LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_mk_bar, 5, LV_PART_MAIN);
    lv_obj_set_style_radius(s_mk_bar, 5, LV_PART_INDICATOR);

    // Temperature bar card (measured temp, 20..100, red zone > 60)
    s_temp_card = make_card(scr, 16, 128, 208, 46);
    s_temp_title = make_label(s_temp_card, FONT_CN14, COL_DIM,
                              LV_TEXT_ALIGN_LEFT);
    lv_obj_set_pos(s_temp_title, 12, 3);
    lv_label_set_text(s_temp_title, "实测水温");
    s_temp_value = make_label(s_temp_card, &lv_font_montserrat_20, COL_RED,
                              LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_temp_value, 90);
    lv_obj_set_pos(s_temp_value, 106, 1);
    lv_label_set_text(s_temp_value, "--");
    s_temp_bar = lv_bar_create(s_temp_card);
    lv_obj_set_size(s_temp_bar, 184, 8);
    lv_obj_set_pos(s_temp_bar, 12, 21);
    lv_bar_set_range(s_temp_bar, 20, 100);
    lv_bar_set_value(s_temp_bar, 20, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_temp_bar, lv_color_hex(COL_SEG), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_temp_bar, lv_color_hex(COL_RED),
                              LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_temp_bar, 4, LV_PART_MAIN);
    lv_obj_set_style_radius(s_temp_bar, 4, LV_PART_INDICATOR);
    s_temp_redzone = lv_obj_create(s_temp_card);
    // 60..100 of the 20..100 bar: x = 12 + 184*40/80, w = 184*40/80
    lv_obj_set_size(s_temp_redzone, 92, 8);
    lv_obj_set_pos(s_temp_redzone, 104, 21);
    lv_obj_set_style_bg_color(s_temp_redzone, lv_color_hex(0x5A2430), 0);
    lv_obj_set_style_bg_opa(s_temp_redzone, LV_OPA_60, 0);
    lv_obj_set_style_border_width(s_temp_redzone, 0, 0);
    lv_obj_set_style_radius(s_temp_redzone, 4, 0);
    lv_obj_clear_flag(s_temp_redzone, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_move_background(s_temp_redzone);
    s_temp_ticks = make_label(s_temp_card, FONT_CN14, COL_DIM,
                              LV_TEXT_ALIGN_LEFT);
    lv_obj_set_pos(s_temp_ticks, 12, 31);
    lv_label_set_text(s_temp_ticks, "20        60防烫        100");

    s_mk_banner = make_card(scr, 16, 176, 208, 30);
    lv_obj_set_style_radius(s_mk_banner, 12, 0);
    s_mk_banner_label = make_label(s_mk_banner, FONT_CN14, COL_ORANGE,
                                   LV_TEXT_ALIGN_CENTER);
    lv_label_set_long_mode(s_mk_banner_label, LV_LABEL_LONG_WRAP);
    lv_label_set_text(s_mk_banner_label, "");

    s_mk_chart_card = make_card(scr, 16, 212, 208, 70);
    s_mk_chart_title = make_label(s_mk_chart_card, FONT_CN14, COL_DIM,
                                  LV_TEXT_ALIGN_LEFT);
    lv_obj_set_pos(s_mk_chart_title, 10, 3);
    lv_label_set_text(s_mk_chart_title, "液重 / 流速");
    s_mk_chart_note = make_label(s_mk_chart_card, FONT_CN14, COL_DIM,
                                 LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_mk_chart_note, 90);
    lv_obj_set_pos(s_mk_chart_note, 108, 3);
    lv_label_set_text(s_mk_chart_note, "");
    build_chart(s_mk_chart_card, 19, 24, &s_mk_chart, &s_mk_ser_w,
                &s_mk_ser_f, &s_mk_ser_t, &s_mk_ser_ref);
    // v5.31 reference axes: left green = liquid weight g (top),
    // right orange = flow g/s (top, fixed 5.0), X = seconds below.
    lv_obj_set_size(s_mk_chart, 150, 24);
    lv_obj_set_pos(s_mk_chart, 32, 19);
    s_mk_chart_yw = make_label(s_mk_chart_card, &lv_font_montserrat_12,
                               COL_GREEN, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_mk_chart_yw, 30);
    lv_obj_set_pos(s_mk_chart_yw, 0, 17);
    lv_label_set_text(s_mk_chart_yw, "36");
    s_mk_chart_yf = make_label(s_mk_chart_card, &lv_font_montserrat_12,
                               COL_ORANGE, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_mk_chart_yf, 22);
    lv_obj_set_pos(s_mk_chart_yf, 184, 17);
    lv_label_set_text(s_mk_chart_yf, "5.0");
    {
        lv_obj_t *yz = make_label(s_mk_chart_card, &lv_font_montserrat_12,
                                  COL_DIM, LV_TEXT_ALIGN_RIGHT);
        lv_obj_set_width(yz, 30);
        lv_obj_set_pos(yz, 0, 32);
        lv_label_set_text(yz, "0");
        const char *xt[3] = { "0s", "", "" };
        const int xx[3] = { 32, 87, 142 };
        const lv_text_align_t xa[3] = { LV_TEXT_ALIGN_LEFT,
                                        LV_TEXT_ALIGN_CENTER,
                                        LV_TEXT_ALIGN_RIGHT };
        for (int i = 0; i < 3; i++) {
            s_mk_chart_x[i] = make_label(s_mk_chart_card,
                                         &lv_font_montserrat_12,
                                         COL_DIM, xa[i]);
            lv_obj_set_width(s_mk_chart_x[i], 44);
            lv_obj_set_pos(s_mk_chart_x[i], xx[i], 44);
            lv_label_set_text(s_mk_chart_x[i], xt[i]);
        }
    }

    // CERA+ home hero: same design language as the DOT espresso page
    // (big white weight left, temp right, orange timer, sub line).
    s_cera_hero = lv_obj_create(scr);
    lv_obj_set_size(s_cera_hero, 240, 128);
    lv_obj_set_pos(s_cera_hero, 0, 44);
    lv_obj_set_style_bg_opa(s_cera_hero, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_cera_hero, 0, 0);
    lv_obj_set_style_pad_all(s_cera_hero, 0, 0);
    lv_obj_clear_flag(s_cera_hero, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *hl = make_label(s_cera_hero, FONT_CN14, COL_DIM,
                              LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(hl, 90);
    lv_obj_set_pos(hl, 16, 0);
    lv_label_set_text(hl, "液重");
    s_cera_hero_w = make_label(s_cera_hero, &lv_font_montserrat_48,
                               COL_INK, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_cera_hero_w, 170);
    lv_obj_set_pos(s_cera_hero_w, 12, 12);
    lv_label_set_text(s_cera_hero_w, "0.0");
    s_cera_hero_u = make_label(s_cera_hero, &lv_font_montserrat_20, COL_DIM,
                              LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_cera_hero_u, 24);
    lv_obj_set_pos(s_cera_hero_u, 120, 32);
    lv_label_set_text(s_cera_hero_u, "g");
    s_cera_hero_temp = make_label(s_cera_hero, &lv_font_montserrat_28,
                                  COL_RED, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(s_cera_hero_temp, 62);
    lv_obj_set_pos(s_cera_hero_temp, 166, 12);
    lv_label_set_text(s_cera_hero_temp, "--");
    lv_obj_t *ht = make_label(s_cera_hero, FONT_CN14, COL_DIM,
                              LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_width(ht, 62);
    lv_obj_set_pos(ht, 166, 44);
    lv_label_set_text(ht, "水温");
    s_cera_hero_timer = make_label(s_cera_hero, &lv_font_montserrat_36,
                                   COL_ORANGE, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_cera_hero_timer, 170);
    lv_obj_set_pos(s_cera_hero_timer, 14, 70);
    lv_label_set_text(s_cera_hero_timer, "00:00.0");
    s_cera_hero_sub = make_label(s_cera_hero, FONT_CN14, COL_DIM,
                                 LV_TEXT_ALIGN_LEFT);
    lv_obj_set_width(s_cera_hero_sub, 212);
    lv_obj_set_pos(s_cera_hero_sub, 14, 110);
    lv_label_set_text(s_cera_hero_sub, "");

    s_mk_hint = make_label(scr, FONT_CN14, COL_HINT, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_mk_hint, 240);
    lv_obj_set_pos(s_mk_hint, 0, 272);
    style_hint(s_mk_hint);
    lv_label_set_text(s_mk_hint, "");
    // v4.8 key-diagnosis line, kept on CERA+ pages too (v5).
    s_mk_diag = make_label(scr, FONT_CN14, COL_DIM, LV_TEXT_ALIGN_CENTER);
    lv_obj_set_width(s_mk_diag, 240);
    lv_obj_set_pos(s_mk_diag, 0, 290);
    style_hint(s_mk_diag);
    lv_obj_add_flag(s_mk_diag, LV_OBJ_FLAG_HIDDEN); // v5.7 diag line removed
    lv_label_set_text(s_mk_diag, "");

    // Animated selection frame: slides/resizes to the selected row or
    // card (150 ms ease-out) instead of the highlight jumping.
    s_cursor = lv_obj_create(scr);
    lv_obj_set_size(s_cursor, 60, 28);
    lv_obj_set_pos(s_cursor, 16, 48);
    lv_obj_set_style_bg_opa(s_cursor, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_cursor, 2, 0);
    lv_obj_set_style_border_color(s_cursor, lv_color_hex(COL_BLUE), 0);
    lv_obj_set_style_radius(s_cursor, 14, 0);
    lv_obj_set_style_pad_all(s_cursor, 0, 0);
    lv_obj_clear_flag(s_cursor, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(s_cursor, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_cursor, LV_OBJ_FLAG_HIDDEN);

    s_probe_card = make_card(scr, 16, 90, 208, 176);
    lv_obj_set_style_radius(s_probe_card, 14, 0);
    for (int i = 0; i < PROBE_PAGE_LINES; i++) {
        s_probe_line[i] = make_label(s_probe_card, FONT_CN14, COL_INK,
                                     LV_TEXT_ALIGN_LEFT);
        lv_obj_set_width(s_probe_line[i], 196);
        lv_obj_set_pos(s_probe_line[i], 8, 5 + i * 17);
        lv_label_set_text(s_probe_line[i], "");
    }
    mk_hide_all();
}

static const char *mk_phase_name(make_phase_t p)
{
    switch (p) {
    case MAKE_PREP: return "准备";
    case MAKE_HEATING: return "加热";
    case MAKE_PREINF: return "预浸";
    case MAKE_PAUSE: return "暂停";
    case MAKE_EXTRACT: return "萃取";
    case MAKE_DONE: return "完成";
    default: return "";
    }
}

// ---- CERA58 snapshot -> UI text ----
static void cera_link_text(const cera_snapshot_t *s, char *buf, size_t cap)
{
    switch (s->link_state) {
    case CERA_LINK_SCANNING: snprintf(buf, cap, "扫描中"); break;
    case CERA_LINK_CONNECTING:
        if (s->attempt > 1) snprintf(buf, cap, "连接中 第%u次", s->attempt);
        else snprintf(buf, cap, "连接中");
        break;
    case CERA_LINK_HANDSHAKE:
        if (s->attempt > 1) snprintf(buf, cap, "握手中 第%u次", s->attempt);
        else snprintf(buf, cap, "握手中");
        break;
    case CERA_LINK_RETRY_WAIT:
        snprintf(buf, cap, "重试第%u次", s->attempt);
        break;
    case CERA_LINK_READY:
        if (s->device_model[0])
            snprintf(buf, cap, "已连接 %s", s->device_model);
        else if (s->peer_name[0])
            snprintf(buf, cap, "已连接 %s", s->peer_name);
        else
            snprintf(buf, cap, "已连接");
        break;
    case CERA_LINK_DISCONNECTED: snprintf(buf, cap, "已断开"); break;
    default: snprintf(buf, cap, "未连接"); break;
    }
}

// Home-page link text: cumulative attempt count across auto-retry
// sessions (第5次 = first attempt of the second session), and
// 自动重连中 instead of a bare 已断开 while retrying is armed.
static void cera_home_link_text(const cera_snapshot_t *s, char *buf,
                                size_t cap)
{
    int total = s_cera_auto_attempt_base + s->attempt;
    switch (s->link_state) {
    case CERA_LINK_SCANNING:
        if (total > 1) snprintf(buf, cap, "扫描中 第%d次", total);
        else snprintf(buf, cap, "扫描中");
        break;
    case CERA_LINK_CONNECTING:
        snprintf(buf, cap, "连接中 第%d次", total > 0 ? total : 1);
        break;
    case CERA_LINK_HANDSHAKE:
        snprintf(buf, cap, "握手中 第%d次", total > 0 ? total : 1);
        break;
    case CERA_LINK_RETRY_WAIT:
        snprintf(buf, cap, "重试第%d次", total > 0 ? total : 1);
        break;
    case CERA_LINK_DISCONNECTED:
    case CERA_LINK_IDLE:
        if (s_cera_auto_wanted && !s_cera_auto_suppress)
            snprintf(buf, cap, "自动重连中");
        else
            cera_link_text(s, buf, cap);
        break;
    default:
        cera_link_text(s, buf, cap);
        break;
    }
}

static bool cera_link_busy(cera_link_state_t ls)
{
    return ls == CERA_LINK_SCANNING || ls == CERA_LINK_CONNECTING ||
           ls == CERA_LINK_HANDSHAKE || ls == CERA_LINK_RETRY_WAIT;
}

// Arm auto-connect (entering CERA+): first attempt is immediate.
static void cera_auto_arm(void)
{
    s_cera_auto_wanted = true;
    s_cera_auto_suppress = false;
    s_cera_auto_next_ms = 0;
    s_cera_auto_attempt_base = 0;
    s_cera_auto_try_last = true; // remembered machine first
}

// Connect preferring the remembered machine (direct by address, no
// scan wait). If that session fails, auto_tick flips try_last off so
// the next session scans for any Hi-t- machine instead (replaced
// machine / changed address), and success re-remembers it.
static bool cera_connect_preferred(void)
{
    if (s_cera_auto_try_last && s_last_cera.valid) {
        s_cera_connect_by_last = true;
        ESP_LOGI(TAG, "CERA connect: direct to remembered '%s'",
                 s_last_cera.name);
        return cera_connect_addr(s_last_cera.addr, s_last_cera.addr_type,
                                 s_last_cera.name);
    }
    s_cera_connect_by_last = false;
    return cera_connect_start();
}

static bool addr_nonzero(const uint8_t addr[6])
{
    for (int i = 0; i < 6; i++) if (addr[i]) return true;
    return false;
}

// Remember the machine once READY (address+name from the snapshot).
static void last_dev_record_cera(const cera_snapshot_t *cs)
{
    if (!cs->connected || !addr_nonzero(cs->peer_addr)) return;
    if (s_last_cera.valid &&
        memcmp(s_last_cera.addr, cs->peer_addr, 6) == 0 &&
        s_last_cera.addr_type == cs->peer_addr_type &&
        strcmp(s_last_cera.name, cs->peer_name) == 0)
        return;
    s_last_cera.valid = true;
    memcpy(s_last_cera.addr, cs->peer_addr, 6);
    s_last_cera.addr_type = cs->peer_addr_type;
    strncpy(s_last_cera.name, cs->peer_name, sizeof(s_last_cera.name) - 1);
    s_last_cera.name[sizeof(s_last_cera.name) - 1] = '\0';
    ESP_LOGI(TAG, "remembering CERA '%s' ..%02X%02X", s_last_cera.name,
             s_last_cera.addr[1], s_last_cera.addr[0]);
    nvs_save_lastdev();
}

static void last_dev_record_dot(const ble_scale_snapshot_t *snap)
{
    if (!scale_ready_snap(snap, now_ms())) return;
    uint8_t addr[6], type;
    char name[24];
    if (!ble_scale_peer_info(addr, &type, name, sizeof(name))) return;
    if (s_last_dot.valid && memcmp(s_last_dot.addr, addr, 6) == 0 &&
        s_last_dot.addr_type == type &&
        strcmp(s_last_dot.name, name) == 0)
        return;
    s_last_dot.valid = true;
    memcpy(s_last_dot.addr, addr, 6);
    s_last_dot.addr_type = type;
    strncpy(s_last_dot.name, name, sizeof(s_last_dot.name) - 1);
    s_last_dot.name[sizeof(s_last_dot.name) - 1] = '\0';
    ESP_LOGI(TAG, "remembering DOT '%s' ..%02X%02X", s_last_dot.name,
             addr[1], addr[0]);
    ble_scale_set_last_peer(addr, type);
    nvs_save_lastdev();
}

// Nearby list for the scan page: diag devices minus the remembered
// ones (they are shown in the top 上次连接 section instead).
static int scan_nearby_devs(ble_diag_dev_t *out, int max)
{
    ble_diag_dev_t all[BLE_DIAG_MAX];
    int n = ble_diag_list(all, BLE_DIAG_MAX), m = 0;
    for (int i = 0; i < n && m < max; i++) {
        if (s_last_cera.valid &&
            memcmp(all[i].addr, s_last_cera.addr, 6) == 0) continue;
        if (s_last_dot.valid &&
            memcmp(all[i].addr, s_last_dot.addr, 6) == 0) continue;
        out[m++] = all[i];
    }
    return m;
}

// RSSI of a remembered device if it is currently advertising, else 0.
static int last_dev_rssi(const last_dev_t *d)
{
    if (!d->valid) return 0;
    ble_diag_dev_t all[BLE_DIAG_MAX];
    int n = ble_diag_list(all, BLE_DIAG_MAX);
    for (int i = 0; i < n; i++)
        if (memcmp(all[i].addr, d->addr, 6) == 0) return all[i].rssi;
    return 0;
}

// Leaving CERA+: stop wanting the machine, and cancel a session that
// is still scanning/connecting so DOT auto-connect is not paused by a
// page the user already left. A READY link is kept.
static void cera_auto_disarm(void)
{
    s_cera_auto_wanted = false;
    cera_snapshot_t cs;
    cera_snapshot(&cs);
    if (!cs.connected && cera_link_busy(cs.link_state)) {
        ESP_LOGI(TAG, "leaving CERA+: cancelling auto-connect session");
        cera_disconnect();
    }
}

// Called every mk_tick while the CERA+ home page (incl. 菜单/更多
// screens) is showing. The session itself keeps the CeraLib bad-
// connection policy (4 attempts, 2/4/6 s gaps); this layer only
// decides when a new session may start. Retrying never gives up
// while the home page shows (bad connections come in runs): a
// session is 4 attempts with 2/4/6 s gaps (cera_control), then an
// 8 s gap, then the next session — waits cycle 2/4/6/8 s. A dropped
// READY link retries after 2 s (let the machine re-advertise).
// Attempt count shown in the UI accumulates across sessions and
// resets on READY or re-entering CERA+.
static void cera_auto_tick(const cera_snapshot_t *cs, uint32_t now)
{
    cera_link_state_t ls = cs->link_state;
    if (!s_cera_auto_wanted || s_cera_auto_suppress || cs->connected ||
        cera_link_busy(ls)) {
        if (cs->connected) {
            s_cera_auto_attempt_base = 0;
            s_cera_auto_next_ms = 0;
            s_cera_auto_try_last = true;
        }
        s_cera_auto_prev = ls;
        return;
    }
    // Idle/disconnected on the home page: schedule the next session.
    if (s_cera_auto_prev == CERA_LINK_READY) {
        s_cera_auto_next_ms = now + 2000;
        ESP_LOGI(TAG, "CERA link dropped on home page; auto-reconnect "
                      "in 2 s");
    } else if (cera_link_busy(s_cera_auto_prev)) {
        if (s_cera_connect_by_last) {
            // Remembered address did not answer: scan next time.
            s_cera_auto_try_last = false;
            s_cera_connect_by_last = false;
            ESP_LOGI(TAG, "remembered CERA unreachable; next session "
                          "scans for any machine");
        }
        // Session = 4 attempts (0.5/1/2 s gaps); 2 s gap, retry forever.
        s_cera_auto_attempt_base += 4;
        s_cera_auto_next_ms = now + 2000; // v5.15
        ESP_LOGI(TAG, "CERA auto-connect: %d attempts failed; "
                      "retrying in 2 s (attempt %d next)",
                 s_cera_auto_attempt_base,
                 s_cera_auto_attempt_base + 1);
    }
    s_cera_auto_prev = ls;
    if ((int32_t)(now - s_cera_auto_next_ms) < 0) return;
    if (ble_diag_active()) return; // scan page owns the radio
    probe_status_t pst = ble_probe_status();
    if (pst == PROBE_CONNECTING || pst == PROBE_DISCOVERING ||
        pst == PROBE_LIVE)
        return; // read-only probe owns the second link
    ESP_LOGI(TAG, "CERA auto-connect (%s)",
             s_cera_auto_try_last && s_last_cera.valid
                 ? "remembered machine first" : "scan Hi-t-");
    if (!cera_connect_preferred())
        s_cera_auto_next_ms = now + 5000; // refused: do not spin
}

static const char *cera_state_text(const cera_snapshot_t *s)
{
    if (!s->connected) return "未知";
    switch (s->machine_state) {
    case CERA_STATE_IDLE: return "待机";
    case CERA_STATE_HEATING: return "加热中";
    case CERA_STATE_BREWING: return "萃取中";
    case CERA_STATE_DISPENSING: return "出水中";
    case CERA_STATE_DONE: return "完成";
    case CERA_STATE_ERROR: return "异常";
    default: return "未知";
    }
}

// v5.17: machine settings are read-only info; never adopt them over
// the user's home-page settings (device log: adopted temp=77 flow=13
// overwrote the user's 92C / flow 8). Log once per session only.
static void cera_sync_settings(const cera_snapshot_t *s)
{
    if (!s->connected) {
        s_cera_synced = false;
        return;
    }
    if (s_cera_synced || !s->settings_valid) return;
    s_cera_synced = true;
    ESP_LOGI(TAG, "cera machine settings (not adopted): temp=%d flow=%d; "
                  "keeping user temp=%d flow=%d",
             s->target_c, s->flow, s_cera_temp_set, s_cera_flow_set);
}

// Send target temperature (16) + settings (18) to the machine.
// ext_seconds is the inferred extraction-time field (see README).
static bool cera_push_params(int temp_c, int flow, int preinf, int pause,
                             int ext_seconds)
{
    bool a = cera_set_temp_c(temp_c);
    bool b = cera_apply_settings(flow, preinf, pause, ext_seconds);
    ESP_LOGI(TAG, "push params temp=%d flow=%d pre=%d pause=%d ext=%d -> %d%d",
             temp_c, flow, preinf, pause, ext_seconds, a, b);
    return a && b;
}

static int recipe_ext_seconds(const recipe_t *r)
{
    // v5.14: machine ext field (cmd 0x18) is ALWAYS the 120 s
    // backstop (raw 120), exactly like empty-cup dispense which
    // flows fine on device. Before, direct extract pushed
    // extract_s (22-30 s); the inferred conversion
    // (seconds = raw/2 + 60) clamped that to raw 0, far below the
    // vendor app's observed range (120-130 s -> raw 120-140), and
    // the machine ignored / instantly ended extract-only starts
    // while heat-only (ext irrelevant) and dispense (ext 120)
    // worked. Passport still enforces extract_s / target weight
    // auto-stop itself, so the machine timer is only a backstop.
    (void)r;
    return 120;
}

// Draw the extracting chart: liquid weight + flow over time only
// (v5.13: parameter-curve presets/reference trajectory deleted).
static void draw_make_chart(const brew_curve_t *c, int32_t target_tenths)
{
    int32_t pts = c ? c->count : 0;
    int32_t n = pts;
    if (n < 2) n = 2;
    if (n > 60) n = 60;
    lv_chart_set_point_count(s_mk_chart, (uint32_t)n);
    int32_t maxw = target_tenths > 100 ? target_tenths : 100;
    if (c)
        for (int32_t i = 0; i < pts; i++)
            if (c->weight_tenths[i] > maxw) maxw = c->weight_tenths[i];
    int32_t axis_w = maxw + maxw / 10 + 10;
    lv_chart_set_axis_range(s_mk_chart, LV_CHART_AXIS_PRIMARY_Y, 0, axis_w);
    lv_chart_set_axis_range(s_mk_chart, LV_CHART_AXIS_SECONDARY_Y, 0, 50);
    // v5.31 axis reference labels.
    {
        char ab[16];
        snprintf(ab, sizeof(ab), "%ld", (long)((axis_w + 5) / 10));
        set_text_if_changed(s_mk_chart_yw, ab);
        uint32_t dur_s = c ? c->duration_ms / 1000 : 0;
        if (dur_s == 0 && pts > 1)
            dur_s = (uint32_t)(pts - 1) * BREW_SAMPLE_MS / 1000;
        if (dur_s > 0) {
            snprintf(ab, sizeof(ab), "%lus", (unsigned long)(dur_s / 2));
            set_text_if_changed(s_mk_chart_x[1], ab);
            snprintf(ab, sizeof(ab), "%lus", (unsigned long)dur_s);
            set_text_if_changed(s_mk_chart_x[2], ab);
        } else {
            set_text_if_changed(s_mk_chart_x[1], "");
            set_text_if_changed(s_mk_chart_x[2], "");
        }
    }
    for (int32_t i = 0; i < n; i++) {
        int32_t w = 0, f = 0;
        if (c && pts >= 2) {
            int32_t idx = (i * (pts - 1)) / (n - 1);
            w = c->weight_tenths[idx] < 0 ? 0 : c->weight_tenths[idx];
            f = c->flow_tenths[idx];
        }
        lv_chart_set_series_value_by_id(s_mk_chart, s_mk_ser_ref,
                                        (uint32_t)i, 0);
        lv_chart_set_series_value_by_id(s_mk_chart, s_mk_ser_w, (uint32_t)i, w);
        lv_chart_set_series_value_by_id(s_mk_chart, s_mk_ser_f, (uint32_t)i, f);
        lv_chart_set_series_value_by_id(s_mk_chart, s_mk_ser_t,
                                        (uint32_t)i, 0);
    }
    lv_chart_refresh(s_mk_chart);
}

static void temp_card_show(int y, const cera_snapshot_t *cs)
{
    lv_obj_set_pos(s_temp_card, 16, y);
    lv_obj_clear_flag(s_temp_card, LV_OBJ_FLAG_HIDDEN);
    char buf[24];
    if (cs->connected && cs->water_temp_c >= 0) {
        snprintf(buf, sizeof(buf), "%d C", cs->water_temp_c);
        int v = cs->water_temp_c;
        if (v < 20) v = 20;
        if (v > 100) v = 100;
        if (lv_bar_get_value(s_temp_bar) != v)
            lv_bar_set_value(s_temp_bar, v, LV_ANIM_OFF);
    } else {
        snprintf(buf, sizeof(buf), "-- C");
        if (lv_bar_get_value(s_temp_bar) != 20)
            lv_bar_set_value(s_temp_bar, 20, LV_ANIM_OFF);
    }
    set_text_if_changed(s_temp_value, buf);
}

static void cursor_update(void)
{
    static lv_obj_t *last_target;
    static int last_x, last_y, last_w, last_h;
    if (!s_cursor_target) {
        lv_obj_add_flag(s_cursor, LV_OBJ_FLAG_HIDDEN);
        last_target = NULL;
        return;
    }
    int x = lv_obj_get_x(s_cursor_target);
    int y = lv_obj_get_y(s_cursor_target);
    int w = lv_obj_get_width(s_cursor_target);
    int h = lv_obj_get_height(s_cursor_target);
    bool was_hidden = lv_obj_has_flag(s_cursor, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(s_cursor, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_cursor);
    if (was_hidden || !last_target) {
        lv_obj_set_pos(s_cursor, x, y);
        lv_obj_set_size(s_cursor, w, h);
        anim_to(s_cursor, anim_exec_opa, LV_OPA_TRANSP, LV_OPA_COVER);
    } else if (s_cursor_target != last_target || x != last_x ||
               y != last_y || w != last_w || h != last_h) {
        anim_to(s_cursor, anim_exec_x, lv_obj_get_x(s_cursor), x);
        anim_to(s_cursor, anim_exec_y, lv_obj_get_y(s_cursor), y);
        anim_to(s_cursor, anim_exec_w, lv_obj_get_width(s_cursor), w);
        anim_to(s_cursor, anim_exec_h, lv_obj_get_height(s_cursor), h);
    }
    last_target = s_cursor_target;
    last_x = x; last_y = y; last_w = w; last_h = h;
}

static void mk_tick(lv_timer_t *timer)
{
    (void)timer;
    if (!s_on_make) return;
    ble_scale_snapshot_t snap;
    ble_scale_snapshot(&snap);
    bool ready = scale_ready_snap(&snap, now_ms());
    cera_snapshot_t cs;
    cera_snapshot(&cs);
    cera_sync_settings(&cs);
    last_dev_record_cera(&cs);
    last_dev_record_dot(&snap);
    if (s_mk_page == MK_CERA_HOME) cera_auto_tick(&cs, now_ms());
    char buf[128], buf2[128];
    uint32_t now = now_ms();

    set_text_if_changed(s_mk_status_label, ready ? "秤已连接" : "秤连接中");
    lv_obj_set_style_bg_color(s_mk_status_dot,
        lv_color_hex(ready ? COL_GREEN : COL_ORANGE), 0);
    {
        char pb[16];
        passport_batt_text(pb, sizeof(pb));
        if (cs.connected && cs.battery_raw >= 0 && cs.battery_raw <= 100)
            snprintf(buf, sizeof(buf), "咖啡%d%% %s", cs.battery_raw, pb);
        else
            snprintf(buf, sizeof(buf), "咖啡-- %s", pb);
    }
    set_text_if_changed(s_mk_batt_label, buf);
    mk_hide_all();
    mk_big_reset();
    s_cursor_target = NULL;
    if (s_mk_page != MK_DONE)
        set_bg_g(s_mk_big_card, COL_CARD, 0);

    bool cera_page = s_mk_page == MK_CERA_HOME ||
                     s_mk_page == MK_CERA_SETTINGS ||
                     s_mk_page == MK_CERA_CONFIRM;
    if (cera_page) {
        lv_obj_add_flag(s_mk_seg, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_title, 18, 26);
        lv_obj_set_pos(s_mk_sub, 116, 28);
        // Cyan underline under menu titles only; on the hero home
        // screen it would strike through the 液重 label.
        if (s_mk_page == MK_CERA_HOME && s_cera_sel < 6)
            lv_obj_add_flag(s_mk_underline, LV_OBJ_FLAG_HIDDEN);
        else {
            lv_obj_clear_flag(s_mk_underline, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_pos(s_mk_underline, 16, 48);
        }
    } else {
        // v5.7: segmented control removed on every make page (it
        // overlapped the scan-page title in the user's photo).
        lv_obj_add_flag(s_mk_seg, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_mk_underline, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_underline, 16, 48);
        lv_obj_set_pos(s_mk_title, 18, 26);
        lv_obj_set_pos(s_mk_sub, 116, 28);
    }

    switch (s_mk_page) {
    case MK_HEATING: {
        bool real = s_make.heating_hold;
        int target = s_make.recipe.temp_c;
        bool reached = real && cs.connected && cs.water_temp_c >= target - 1;
        set_text_if_changed(s_mk_title, s_make.recipe.name);
        set_text_if_changed(s_mk_sub, reached ? "已到温" : "加热中");
        lv_obj_clear_flag(s_mk_big_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_big_card, 16, 64);
        if (real && cs.connected && cs.water_temp_c >= 0)
            snprintf(buf, sizeof(buf), "%d", cs.water_temp_c);
        else
            snprintf(buf, sizeof(buf), "%d", target);
        char sub[40];
        snprintf(sub, sizeof(sub), "目标 %d 度", target);
        mk_big_stacked(real ? "实测水温" : "目标温度（模拟）", buf, "度",
                       sub, "", COL_RED);
        temp_card_show(146, &cs);
        lv_obj_set_size(s_temp_card, 208, 46);
        lv_obj_clear_flag(s_temp_ticks, LV_OBJ_FLAG_HIDDEN);
        if (!real) {
            lv_obj_clear_flag(s_mk_bar, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_pos(s_mk_bar, 26, 194);
            lv_obj_set_size(s_mk_bar, 188, 10);
            uint32_t remain = make_phase_remaining_ms(&s_make, now);
            int pct = 100 - (int)(remain * 100 / MAKE_HEAT_SIM_MS);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            if (lv_bar_get_value(s_mk_bar) != pct)
                lv_bar_set_value(s_mk_bar, pct, LV_ANIM_OFF);
            mk_row_setup(0, 232, 30);
            mk_row_set(0, "未连接咖啡机", "模拟加热",
                       ST_NORMAL);
        } else if (reached && s_make.auto_countdown_active) {
            uint32_t left = make_auto_extract_remaining_ms(&s_make, now);
            if (s_make.use_weight)
                snprintf(buf, sizeof(buf), "已到温，%lu秒后自动萃取",
                         (unsigned long)((left + 999) / 1000));
            else
                snprintf(buf, sizeof(buf), "无秤·%lu秒后自动萃取",
                         (unsigned long)((left + 999) / 1000));
            banner_set(194, 32, buf, COL_GOLD, 0xFFFFFF);
        } else if (reached) {
            banner_set(194, 32, s_make.use_weight
                                    ? "已到温，按●开始萃取"
                                    : "无秤·已到温，按●萃取",
                       COL_GOLD, 0xFFFFFF);
        } else {
            mk_row_setup(0, 218, 32);
            mk_row_set(0, cs.connected ? (s_make.use_weight
                                             ? "咖啡机加热中" : "加热中")
                                       : "咖啡机已断开",
                       s_make.use_weight ? cera_state_text(&cs)
                                         : "无秤·按时间停",
                       ST_NORMAL);
        }
        if (cs.disconnected_while_running)
            banner_set(64, 48, "连接已断开，机器可能在运行\n请手动停机",
                       COL_RED, 0xFFFFFF);
        set_text_if_changed(s_mk_hint, real
            ? (s_make.auto_countdown_active
                   ? "任意键取消自动萃取"
                   : reached ? "●开始萃取·▼停机"
                   : s_auto_extract ? "加热中·到温自动萃取"
                                    : "加热中·到温按●萃取")
            : "●跳过加热·▼取消");
        break;
    }
    case MK_STAGE: {
        char tbuf[16];
        fmt_time(tbuf, sizeof(tbuf), make_elapsed_ms(&s_make, now));
        set_text_if_changed(s_mk_title, mk_phase_name(s_make.phase));
        snprintf(buf, sizeof(buf), "用时 %s", tbuf);
        set_text_if_changed(s_mk_sub, buf);
        // Stacked liquid-weight card: large value, small unit beside,
        // target small below, progress bar inside the card bottom.
        lv_obj_clear_flag(s_mk_big_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_big_card, 16, 64);
        char tg[16], sub[40], corner[24];
        fmt_tenths(tg, sizeof(tg), s_make.recipe.target_tenths);
        if (s_make.use_weight)
            snprintf(sub, sizeof(sub), "目标 %s 克", tg);
        else
            snprintf(sub, sizeof(sub), "无秤 · 萃取 %d 秒自动停",
                     s_make.recipe.extract_s);
        int pct = s_make.recipe.target_tenths > 0
                      ? (int)(s_weight_tenths * 100 /
                              s_make.recipe.target_tenths)
                      : 0;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        if (s_make.phase == MAKE_EXTRACT) {
            if (s_make.use_weight) {
                fmt_tenths(buf, sizeof(buf), s_weight_tenths);
                snprintf(corner, sizeof(corner), "%d%%", pct);
            } else {
                snprintf(buf, sizeof(buf), "--.-");
                uint32_t ems = make_extract_elapsed_ms(&s_make, now);
                uint32_t lim = (uint32_t)s_make.recipe.extract_s * 1000u;
                snprintf(corner, sizeof(corner), "剩%lu秒",
                         (unsigned long)((lim > ems ? lim - ems : 0) +
                                          999) / 1000);
                pct = lim ? (int)(ems * 100 / lim) : 0;
                if (pct > 100) pct = 100;
            }
            mk_big_stacked("液重", buf, "克", sub, corner, COL_INK);
            // Progress bar: target weight, or extract time (no scale).
            lv_obj_clear_flag(s_mk_bar, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_pos(s_mk_bar, 30, 139);
            lv_obj_set_size(s_mk_bar, 180, 4);
            if (lv_bar_get_value(s_mk_bar) != pct)
                lv_bar_set_value(s_mk_bar, pct, LV_ANIM_OFF);
        } else {
            uint32_t remain = make_phase_remaining_ms(&s_make, now);
            snprintf(buf, sizeof(buf), "%lu",
                     (unsigned long)((remain + 999) / 1000));
            mk_big_stacked("阶段剩余", buf, "秒", sub, "", COL_INK);
        }
        // Mini cards: flow (left) / remaining to target (middle) /
        // water temperature (right). Units live in the small titles.
        char fl[16], left[16];
        fmt_tenths(fl, sizeof(fl), s_flow_tenths < 0 ? 0 : s_flow_tenths);
        int32_t remain_t = s_make.recipe.target_tenths - s_weight_tenths;
        fmt_tenths(left, sizeof(left), remain_t > 0 ? remain_t : 0);
        mk_card_setup(0, 16, 148, 65, 34);
        mk_card_set(0, "流速 g/s", s_make.use_weight ? fl : "--",
                    ST_NORMAL);
        lv_obj_set_style_text_color(s_mk_card_v[0],
                                    lv_color_hex(COL_ORANGE), 0);
        mk_card_setup(1, 87, 148, 65, 34);
        if (s_make.use_weight) {
            mk_card_set(1, "还差 克", remain_t > 0 ? left : "已达标",
                        ST_NORMAL);
        } else {
            uint32_t ems = make_extract_elapsed_ms(&s_make, now);
            uint32_t lim = (uint32_t)s_make.recipe.extract_s * 1000u;
            snprintf(left, sizeof(left), "%lu",
                     (unsigned long)((lim > ems ? lim - ems : 0) + 999) /
                         1000);
            mk_card_set(1, "剩余 秒", left, ST_NORMAL);
        }
        lv_obj_set_style_text_color(s_mk_card_v[1],
                                    lv_color_hex(COL_GOLD), 0);
        mk_card_setup(2, 158, 148, 66, 34);
        if (cs.connected && cs.water_temp_c >= 0)
            snprintf(buf2, sizeof(buf2), "%d", cs.water_temp_c);
        else
            snprintf(buf2, sizeof(buf2), "--");
        mk_card_set(2, "水温 度", buf2, ST_NORMAL);
        lv_obj_set_style_text_color(s_mk_card_v[2],
                                    lv_color_hex(COL_RED), 0);
        // Chart: time + liquid weight + flow only.
        lv_obj_clear_flag(s_mk_chart_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_chart_card, 16, 186);
        lv_obj_set_size(s_mk_chart_card, 208, 56);
        lv_obj_set_size(s_mk_chart, 150, 24);
        set_text_if_changed(s_mk_chart_title, "绿液重 橙流速");
        snprintf(buf, sizeof(buf), "0:00 - %s", tbuf);
        set_text_if_changed(s_mk_chart_note, buf);
        if (s_make.curve.count != s_mk_chart_drawn ||
            s_mk_chart_page != s_mk_page) {
            s_mk_chart_drawn = s_make.curve.count;
            s_mk_chart_page = s_mk_page;
            draw_make_chart(&s_make.curve, s_make.recipe.target_tenths);
        }
        if (cs.disconnected_while_running)
            banner_set(64, 48, "连接已断开，机器可能在运行\n请手动停机",
                       COL_RED, 0xFFFFFF);
        set_text_if_changed(s_mk_hint, cs.connected
            ? "●停机" : "●停止·请手动停机");
        break;
    }
    case MK_DONE: {
        set_text_if_changed(s_mk_title, s_make.recipe.name);
        set_text_if_changed(s_mk_sub, "完成");
        lv_obj_clear_flag(s_mk_big_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_big_card, 16, 64);
        bool flash_on = s_mk_flash &&
                        ((now - s_mk_done_at_ms) / 500) % 2 == 0 &&
                        now - s_mk_done_at_ms < 4000;
        lv_obj_set_style_bg_color(s_mk_big_card,
            lv_color_hex(flash_on ? 0x14351F : COL_CARD), 0);
        // v5.28: pump stopped at target, but the reading keeps
        // updating live (drips still landing) instead of freezing
        // at final_tenths.
        if (s_make.use_weight)
            fmt_tenths(buf, sizeof(buf), s_weight_tenths);
        else
            snprintf(buf, sizeof(buf), "--.-");
        char tg0[16], sub[40];
        fmt_tenths(tg0, sizeof(tg0), s_make.recipe.target_tenths);
        if (s_make.use_weight)
            snprintf(sub, sizeof(sub), "目标 %s 克", tg0);
        else
            snprintf(sub, sizeof(sub), "无秤 · 按时间停");
        mk_big_stacked("液重", buf, "克", sub,
                       s_make.target_reached ? "已达标"
                       : s_make.time_reached ? "已到时" : "", COL_INK);
        if (s_make.target_reached || s_make.time_reached)
            banner_set(146, 30,
                       s_make.time_reached
                           ? (s_mk_auto_stopped
                                  ? "已到萃取时间，已自动停机"
                                  : "已到萃取时间，请停机")
                           : (s_mk_auto_stopped
                                  ? "已达目标液重，已自动停机"
                                  : "已达目标液重，请停机"),
                       s_mk_auto_stopped ? COL_GREEN : COL_ORANGE,
                       0xFFFFFF);
        mk_row_setup(0, 204, 28);
        snprintf(buf, sizeof(buf), "用时 %lu 秒",
                 (unsigned long)(s_make.total_ms / 1000));
        if (s_make.use_weight)
            snprintf(buf2, sizeof(buf2), "目标 %s 克", tg0);
        else
            snprintf(buf2, sizeof(buf2), "按时间停");
        mk_row_set(0, buf, buf2, ST_NORMAL);
        mk_row_setup(1, 238, 28);
        snprintf(buf, sizeof(buf), "预浸 %lu 秒",
                 (unsigned long)(s_make.preinf_ms / 1000));
        snprintf(buf2, sizeof(buf2), "萃取 %lu 秒",
                 (unsigned long)(s_make.extract_ms / 1000));
        mk_row_set(1, buf, buf2, ST_NORMAL);
        set_text_if_changed(s_mk_hint, "●返回主页·[长按▼] 返回");
        break;
    }
    case MK_SCAN: {
        // Entering scan cancels any auto-connect session (async), so
        // diag start may be refused for a moment; retry throttled.
        if (!ble_diag_active() &&
            (int32_t)(now - s_diag_retry_ms) >= 0) {
            s_diag_retry_ms = now + 1000;
            ble_diag_start();
        }
        set_text_if_changed(s_mk_title, "设备扫描");
        ble_diag_dev_t devs[BLE_DIAG_MAX];
        int n = scan_nearby_devs(devs, BLE_DIAG_MAX);
        snprintf(buf, sizeof(buf), "已发现%d台", n);
        set_text_if_changed(s_mk_sub, buf);
        // v5.10 partitioned list. Selection slots: 0 = last CERA,
        // 1 = last DOT, 2 = 上次探针记录, 3.. = nearby devices
        // (remembered devices excluded there, shown on top instead).
        int total = n + 3;
        if (s_mk_scan_sel >= total) s_mk_scan_sel = total - 1;
        if (s_mk_scan_sel < 0) s_mk_scan_sel = 0;
        // Section headers (rows 6/7, not selectable).
        mk_row_setup(6, 76, 20);
        mk_row_set(6, "上次连接", "", ST_NORMAL);
        mk_row_setup(7, 156, 20);
        mk_row_set(7, "附近设备", "", ST_NORMAL);
        // Last-connection rows.
        const last_dev_t *lasts[2] = { &s_last_cera, &s_last_dot };
        for (int i = 0; i < 2; i++) {
            mk_row_setup(i, 98 + i * 29, 26);
            if (lasts[i]->valid) {
                int rssi = last_dev_rssi(lasts[i]);
                (void)rssi;
                if (i == 0)
                    snprintf(buf, sizeof(buf), "%s",
                             cs.connected ? "已连接" : "●直连");
                else
                    snprintf(buf, sizeof(buf), "%s",
                             ready ? "已连接" : "自动连接");
                char nm[16];
                snprintf(nm, sizeof(nm), "%.13s",
                         lasts[i]->name[0] ? lasts[i]->name
                                           : (i == 0 ? "咖啡机"
                                                     : "泰摩秤"));
                mk_row_set(i, nm, buf,
                           s_mk_scan_sel == i ? ST_SEL : ST_NORMAL);
            } else {
                mk_row_set(i, i == 0 ? "咖啡机" : "泰摩秤", "暂无记录",
                           s_mk_scan_sel == i ? ST_SEL : ST_NORMAL);
            }
        }
        // Nearby rows: probe record first, then devices, 4 visible.
        int near_total = n + 1;
        int near_sel = s_mk_scan_sel - 2;
        int start = near_sel > 3 ? near_sel - 3 : 0;
        if (start > near_total - 4 && near_total > 4)
            start = near_total - 4;
        if (start < 0) start = 0;
        for (int row = 0; row < 4 && start + row < near_total; row++) {
            int idx = start + row; // 0 = probe, 1.. = devices
            mk_row_setup(2 + row, 178 + row * 29, 26);
            if (idx == 0) {
                mk_row_set(2 + row, "上次探针记录", "只读回看",
                           s_mk_scan_sel == 2 ? ST_SEL : ST_NORMAL);
            } else {
                const ble_diag_dev_t *d = &devs[idx - 1];
                const char *nm = d->name[0] ? d->name : "(无名称)";
                if (d->is_cera)
                    snprintf(buf, sizeof(buf), "%ddB ..%02X%02X ●直连",
                             d->rssi, d->addr[1], d->addr[0]);
                else if (d->uuid_count > 0)
                    snprintf(buf, sizeof(buf), "%ddB ..%02X%02X %04X",
                             d->rssi, d->addr[1], d->addr[0],
                             d->uuids16[0]);
                else
                    snprintf(buf, sizeof(buf), "%ddB ..%02X%02X",
                             d->rssi, d->addr[1], d->addr[0]);
                mk_row_set(2 + row, nm, buf,
                           s_mk_scan_sel == idx + 2 ? ST_SEL : ST_NORMAL);
            }
        }
        s_cursor_target = s_mk_scan_sel < 2
                              ? s_mk_row[s_mk_scan_sel]
                              : s_mk_row[2 + (near_sel - start)];
        set_text_if_changed(s_mk_hint, n ? "●直连·长按▲探针·[长按▼] 返回" : "扫描中·咖啡机开机·关小程序");
        break;
    }
    case MK_PROBE_CONFIRM: {
        set_text_if_changed(s_mk_title, "只读探针");
        set_text_if_changed(s_mk_sub, s_probe_dev.name);
        lv_obj_clear_flag(s_probe_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_probe_card, 16, 66);
        bool ctrl_active = cs.link_state != CERA_LINK_IDLE &&
                           cs.link_state != CERA_LINK_DISCONNECTED;
        const char *lines[] = {
            "只读探针，不会控制机器",
            "不写命令，只订阅通知",
            "与咖啡机控制互斥",
            ctrl_active ? "咖啡机控制连接中" : "",
            ctrl_active ? "●先断开控制，再按●探" : "",
            "",
            "手动加热/萃取请用机身",
            ready ? "秤保持连接" : "秤未连接",
            "",
            "● 开始探",
        };
        for (int i = 0; i < PROBE_PAGE_LINES; i++)
            set_text_if_changed(s_probe_line[i], lines[i]);
        set_text_if_changed(s_mk_hint, "●开始·[长按▼] 返回");
        break;
    }
    case MK_PROBE: {
        uint32_t rev = ble_probe_revision();
        if (rev != s_probe_seen_rev || !s_probe_have_snap) {
            s_probe_seen_rev = rev;
            s_probe_have_snap = ble_probe_snapshot(&s_probe_snap);
            if (s_probe_have_snap) {
                if (s_probe_view == 0) {
                    s_probe_line_count = probe_format_table(
                        &s_probe_snap, s_probe_lines, PROBE_MAX_LINES);
                } else {
                    s_probe_line_count = 0;
                    for (int i = 0; i < s_probe_snap.notif_count &&
                                    s_probe_line_count < PROBE_MAX_LINES;
                         i++) {
                        const probe_notif_t *nt =
                            probe_notif_at(&s_probe_snap, i);
                        if (nt)
                            probe_format_notif(
                                nt, s_probe_lines[s_probe_line_count++],
                                PROBE_LINE_LEN);
                    }
                    if (s_probe_line_count == 0)
                        snprintf(s_probe_lines[s_probe_line_count++],
                                 PROBE_LINE_LEN, "(no notify yet)");
                }
            } else {
                s_probe_line_count = 0;
            }
        }
        probe_status_t pst = ble_probe_status();
        const char *pst_text =
            pst == PROBE_CONNECTING ? "连接中" :
            pst == PROBE_DISCOVERING ? "枚举中" :
            pst == PROBE_LIVE ? "记录中" :
            pst == PROBE_DISCONNECTED ? "已断开" :
            pst == PROBE_ERROR ? "连接失败" : "上次记录";
        set_text_if_changed(s_mk_title,
                            s_probe_view == 0 ? "服务表" : "通知日志");
        snprintf(buf, sizeof(buf), "%s·通知%lu", pst_text,
                 (unsigned long)(s_probe_have_snap
                                     ? s_probe_snap.notif_total : 0));
        set_text_if_changed(s_mk_sub, buf);
        lv_obj_clear_flag(s_probe_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_probe_card, 16, 66);
        int pages = (s_probe_line_count + PROBE_PAGE_LINES - 1) /
                    PROBE_PAGE_LINES;
        if (pages < 1) pages = 1;
        if (s_probe_page >= pages) s_probe_page = pages - 1;
        if (s_probe_page < 0) s_probe_page = 0;
        if (s_probe_view == 1 && pst == PROBE_LIVE)
            s_probe_page = pages - 1;
        for (int i = 0; i < PROBE_PAGE_LINES; i++) {
            int li = s_probe_page * PROBE_PAGE_LINES + i;
            set_text_if_changed(s_probe_line[i],
                                li < s_probe_line_count
                                    ? s_probe_lines[li] : "");
        }
        snprintf(buf2, sizeof(buf2), "翻页%d/%d·●切换·[长按▼] 返回",
                 s_probe_page + 1, pages);
        set_text_if_changed(s_mk_hint, buf2);
        break;
    }
    case MK_CERA_HOME: {
        // Same design language as the DOT espresso page: top title +
        // state, huge white weight, temp right, orange timer, then a
        // big start button and setting cards (blue-bar list style).
        // v5.20: home sel 0..5, then one merged menu page sel 6..12
        // (7 items, no page numbers; recipes/curves deleted in v5.13
        // left too few entries for three screens).
        bool home_more = s_cera_sel >= 6;
        set_text_if_changed(s_mk_title,
                            home_more ? "CERA+菜单" : "CERA+控制");
        if (home_more && !cs.connected)
            cera_home_link_text(&cs, buf, sizeof(buf));
        else if (home_more)
            snprintf(buf, sizeof(buf), "%s", cera_state_text(&cs));
        else if (cs.reservation_valid && cs.reservation_on)
            snprintf(buf, sizeof(buf), "预约%02u:%02u自启",
                     cs.reservation_hour, cs.reservation_minute);
        else if (cs.connected)
            snprintf(buf, sizeof(buf), "%s", cera_state_text(&cs));
        else
            cera_home_link_text(&cs, buf, sizeof(buf)); // 扫描中 第N次…
        set_text_if_changed(s_mk_sub, buf);
        if (!home_more) {
            lv_obj_clear_flag(s_cera_hero, LV_OBJ_FLAG_HIDDEN);
            if (ready && s_have_weight)
                fmt_tenths(buf, sizeof(buf), s_weight_tenths);
            else snprintf(buf, sizeof(buf), "--.-");
            set_text_if_changed(s_cera_hero_w, buf);
            // Unit hugs the number (was fixed far right, v5.7 photo).
            int ww = 0;
            for (const char *c = buf; *c; c++)
                ww += (*c == '.') ? 14 : (*c == '-') ? 20 : 28;
            lv_obj_set_pos(s_cera_hero_u, 14 + ww, 32);
            if (cs.connected && cs.water_temp_c >= 0)
                snprintf(buf, sizeof(buf), "%d°", cs.water_temp_c);
            else
                snprintf(buf, sizeof(buf), "--°");
            set_text_if_changed(s_cera_hero_temp, buf);
            uint32_t rms = cs.running ? cs.run_ms : 0;
            snprintf(buf, sizeof(buf), "%02lu:%02lu.%lu",
                     (unsigned long)(rms / 60000),
                     (unsigned long)((rms / 1000) % 60),
                     (unsigned long)((rms / 100) % 10));
            set_text_if_changed(s_cera_hero_timer, buf);
            char tg[16];
            fmt_tenths(tg, sizeof(tg), s_home_target_tenths);
            if (!cs.connected) {
                // v5.10: say what auto-connect is doing, clearly.
                if (cs.link_state == CERA_LINK_SCANNING)
                    snprintf(buf, sizeof(buf), "正在扫描咖啡机");
                else if (cera_link_busy(cs.link_state)) {
                    int total = s_cera_auto_attempt_base + cs.attempt;
                    if (s_cera_connect_by_last && total > 1)
                        snprintf(buf, sizeof(buf),
                                 "连接上次咖啡机 · 第%d次", total);
                    else if (s_cera_connect_by_last)
                        snprintf(buf, sizeof(buf), "连接上次咖啡机");
                    else
                        cera_home_link_text(&cs, buf, sizeof(buf));
                } else if (s_cera_auto_suppress)
                    snprintf(buf, sizeof(buf),
                             cs.link_state == CERA_LINK_DISCONNECTED
                                 ? "已断开 · 菜单可重新连接"
                                 : "未连接 · 菜单可连接");
                else if (s_cera_auto_attempt_base > 0)
                    snprintf(buf, sizeof(buf),
                             "自动重连中 · 第%d次",
                             s_cera_auto_attempt_base + 1);
                else
                    snprintf(buf, sizeof(buf),
                             cs.link_state == CERA_LINK_DISCONNECTED
                                 ? "已断开 · 自动重连中"
                                 : "未连接 · 自动连接中");
            }
            else if (!ready)
                snprintf(buf, sizeof(buf), "无秤 · 按萃取 %d 秒自动停",
                         s_cera_extract_s);
            else
                snprintf(buf, sizeof(buf), "目标 %s 克 · 放杯后一键开始", tg);
            set_text_if_changed(s_cera_hero_sub, buf);
            // Two start buttons: 加热萃取 (heat then extract) and
            // 直接萃取 (extract only, no heating). Running: 停止.
            mk_card_setup(4, 16, 172, 100, 32);
            mk_card_set(4, cs.running ? "停止" : "加热萃取", NULL,
                        s_cera_sel == 0 ? ST_SEL : ST_NORMAL);
            mk_card_setup(5, 124, 172, 100, 32);
            mk_card_set(5, "直接萃取", NULL,
                        s_cera_sel == 1 ? ST_SEL : ST_NORMAL);
            // Setting cards 2x2, blue-bar highlight, yellow adjusting
            char vals[4][32];
            snprintf(vals[0], 32, "水温 %d度", s_cera_temp_set);
            snprintf(vals[1], 32, "流速 %d/15", s_cera_flow_set);
            snprintf(vals[2], 32, "目标 %s克", tg);
            snprintf(vals[3], 32, "萃取 %d秒", s_cera_extract_s);
            for (int i = 0; i < 4; i++) {
                mk_card_setup(i, 16 + (i % 2) * 108, 210 + (i / 2) * 28,
                              100, 25);
                mk_card_set(i, vals[i], NULL,
                            s_cera_sel == i + 2
                                ? (s_cera_adjust ? ST_ADJUST : ST_SEL)
                                : ST_NORMAL);
            }
            s_cursor_target = s_cera_sel <= 1 ? s_mk_card[4 + s_cera_sel]
                                              : s_mk_card[s_cera_sel - 2];
            set_text_if_changed(s_mk_hint, s_cera_adjust
                ? "▲▼调整·●完成·[长按▼] 返回"
                : s_cera_sel <= 1 ? "●开始·▲▼选参数·[长按▼] 返回"
                : "▲▼选行·●调整·[长按▼] 返回");
        } else {
            bool heating = cs.connected &&
                           cs.machine_state == CERA_STATE_HEATING;
            char link[48];
            cera_home_link_text(&cs, link, sizeof(link));
            const char *menu_labels[7] = {
                s_dispense_active ? "停止出水" : "空杯出水",
                heating ? "停止加热" : "加热",
                "萃取设置",
                "设备扫描",
                cs.connected ? "断开咖啡机"
                : cera_link_busy(cs.link_state) ? "取消连接"
                                                : "连接咖啡机",
                "返回主页", "冲煮菜单",
            };
            for (int i = 0; i < 7; i++) {
                mk_row_setup(i, 52 + i * 31, 27); // 7 rows end 265, hint at 272
                mk_row_set(i, menu_labels[i],
                           i == 4 && !cs.connected ? link : ">",
                           s_cera_sel == 6 + i ? ST_SEL : ST_NORMAL);
            }
            s_cursor_target = s_mk_row[s_cera_sel - 6];
            set_text_if_changed(s_mk_hint, "▲▼选行·●确认·[长按▼] 返回");
        }
        if (cs.disconnected_while_running)
            banner_set(46, 48, "连接已断开，机器可能在运行\n请手动停机",
                       COL_RED, 0xFFFFFF);
        break;
    }
    case MK_CERA_SETTINGS: {
        // v5.13 simple settings page (parameter curves deleted):
        // only 到温倒计时 / 自动萃取 / 提前停 remain adjustable here;
        // 水温/流速/目标/萃取时间 are on the home parameter cards.
        set_text_if_changed(s_mk_title, "萃取设置");
        set_text_if_changed(s_mk_sub, "");
        char es[16];
        fmt_tenths(es, sizeof(es), s_early_stop_tenths);
        const char *labels[4] = { "到温倒计时", "自动萃取", "提前停",
                                  "返回主页" };
        char vals[4][24];
        snprintf(vals[0], 24, "%d秒", s_auto_countdown_s);
        snprintf(vals[1], 24, "%s", s_auto_extract ? "开" : "关");
        snprintf(vals[2], 24, "%s克", es);
        snprintf(vals[3], 24, ">");
        for (int i = 0; i < 4; i++) {
            mk_row_setup(i, 54 + i * 36, 32);
            mk_row_set(i, labels[i], vals[i],
                       s_cera_psel == i
                           ? (s_cera_adjust ? ST_ADJUST : ST_SEL)
                           : ST_NORMAL);
        }
        s_cursor_target = s_mk_row[s_cera_psel];
        set_text_if_changed(s_mk_hint, s_cera_adjust
            ? "▲▼调整·●完成·[长按▼] 返回"
            : "▲▼选行·●确认·[长按▼] 返回");
        break;
    }
    case MK_CERA_CONFIRM: {
        set_text_if_changed(s_mk_title,
                            s_dispense_drain ? "排水确认" : "空杯出水确认");
        set_text_if_changed(s_mk_sub, "防干烧确认");
        lv_obj_clear_flag(s_mk_big_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(s_mk_big_card, 16, 50);
        snprintf(buf, sizeof(buf), "%d", s_dispense_target_g);
        mk_big_stacked("目标液重", buf, "克", "达量自动停机", "",
                       COL_INK);
        mk_row_setup(0, 134, 32);
        mk_row_set(0, "无水干烧风险", "请确认", ST_NORMAL);
        lv_obj_set_style_text_color(s_mk_row_l[0], lv_color_hex(COL_RED), 0);
        mk_row_setup(1, 172, 32);
        mk_row_set(1, "确认杯与水", "杯放秤上", ST_NORMAL);
        mk_row_setup(2, 210, 32);
        mk_row_set(2, "达量自动停机",
                   ready ? "先去皮" : "定时15秒", ST_NORMAL);
        set_text_if_changed(s_mk_hint, "▲▼调量·●出水·[长按▼] 返回");
        break;
    }
    }
    cursor_update();
    if (s_toast_until_ms > now)
        set_text_if_changed(s_mk_hint, s_toast);
}

// ---- scale commands ----
static void send_timer(uint8_t action)
{
    // v5.36: after target reached, send NO scale commands at all
    // (timer pause/reset len=9 in the log zeroed the reading with
    // no tare sent). Local timer pauses in brew_logic; reading
    // must stay live until manual end/reset.
    if (s_brew.mode == BREW_MODE_POUROVER) {
        ESP_LOGW(TAG, "timer cmd BLOCKED action=%d pour-over local-only w=%ld",
                 action, (long)s_weight_tenths);
        return;
    }
    if (s_target_no_auto_tare || s_brew.target_paused) {
        ESP_LOGW(TAG, "timer cmd BLOCKED action=%d target_hold=1 w=%ld",
                 action, (long)s_weight_tenths);
        return;
    }
    uint8_t frame[16];
    size_t n = tm_cmd_timer(action, frame, sizeof(frame));
    if (n) ble_scale_send(frame, n);
    ESP_LOGI(TAG, "timer cmd sent action=%d w=%ld", action,
             (long)s_weight_tenths);
}

// Single choke point for EVERY tare command. Logs source; blocks
// automatic tare after target reached until manual end/reset.
static bool scale_tare_send(const char *source, bool automatic)
{
    // v5.36: pour-over NEVER auto-tares, from any source/screen:
    // only manual keys (DOWN vessel tare, OK dose confirm) tare.
    // Espresso cup auto-zero once is unchanged.
    if (automatic && s_brew.mode == BREW_MODE_POUROVER) {
        ESP_LOGW(TAG, "tare BLOCKED source=%s auto=1 pour-over w=%ld",
                 source, (long)s_weight_tenths);
        return false;
    }
    if (automatic && s_target_no_auto_tare) {
        ESP_LOGW(TAG, "tare BLOCKED source=%s auto=1 target_hold=1 w=%ld",
                 source, (long)s_weight_tenths);
        return false;
    }
    // v5.39: CERA extraction done (direct or heating): no automatic
    // tare until the user manually ends the done page.
    if (automatic && s_make_done_hold) {
        ESP_LOGW(TAG, "tare BLOCKED source=%s auto=1 make_done_hold=1 w=%ld",
                 source, (long)s_weight_tenths);
        return false;
    }
    uint8_t frame[16];
    size_t n = tm_cmd_tare(frame, sizeof(frame));
    // v5.41 audit: report the real send result. Returning n>0 made a
    // failed write (scale link down) look sent, so callers locked the
    // cup cycle / unlocked the empty scale for a tare never sent.
    bool sent = n && ble_scale_send(frame, n);
    if (sent) {
        s_last_tare_ms = now_ms();
        s_weight_offset_tenths = 0; // scale zero is now true zero
    }
    ESP_LOGI(TAG, "tare %s source=%s auto=%d w=%ld",
             sent ? "sent" : "FAILED", source,
             automatic ? 1 : 0, (long)s_weight_tenths);
    return sent;
}

// Automatic zero (cup detection / start-press): once per cup cycle.
static bool scale_tare_auto(const char *why)
{
    if (s_cup_zero_locked) {
        ESP_LOGI(TAG, "auto-zero skipped (%s): locked this cup cycle",
                 why);
        return false;
    }
    if (!scale_tare_send(why, true)) return false;
    s_cup_zero_locked = true;
    ESP_LOGI(TAG, "auto-zero fired (%s), locked until cup removed", why);
    return true;
}

// Manual zero (key press): always sends and consumes this cup cycle.
// v5.28: zeroing a tared cup sitting near 0 must stay locked -- the
// old >=30 g rule unlocked it, so added weight auto-zeroed a second
// time. Only zeroing the empty scale after the cup was taken away
// (clear negative) re-arms for the next cup.
static void scale_tare_manual(void)
{
    // Only a tare that actually went out consumes/re-arms the cycle.
    if (scale_tare_send("manual key", false))
        s_cup_zero_locked = s_weight_tenths > -200;
}

static void apply_actions(uint32_t act, bool automatic)
{
    if (act & BREW_ACT_TARE_EMPTY) {
        // v5.30: empty scale at a clear negative (cup taken away):
        // zero it and re-arm; never consumes the cup cycle.
        if (scale_tare_send("brew empty negative", true))
            s_cup_zero_locked = false;
        ESP_LOGI(TAG, "auto-zero empty scale (negative), re-armed");
    }
    if (act & BREW_ACT_TARE) {
        if (automatic) scale_tare_auto("brew cup");
        else scale_tare_manual();
    }
    if (act & BREW_ACT_TIMER_RESET) send_timer(TM_TIMER_RESET);
    if (act & BREW_ACT_TIMER_START) send_timer(TM_TIMER_START);
    if (act & BREW_ACT_TIMER_PAUSE) send_timer(TM_TIMER_PAUSE);
}

// Manual end/reset (PAUSED/DONE -> SETUP/DONE via key) releases
// the v5.33 target tare hold. Resume (UP) does not.
static void target_hold_manual_check(brew_phase_t before)
{
    if ((before == BREW_PHASE_PAUSED || before == BREW_PHASE_DONE) &&
        (s_brew.phase == BREW_PHASE_SETUP ||
         s_brew.phase == BREW_PHASE_DONE) &&
        s_target_no_auto_tare) {
        s_target_no_auto_tare = false;
        s_cup_zero_locked = true; // cup still on scale: no auto tare
        s_brew.cup_zero_locked = true;
        ESP_LOGI(TAG, "target tare hold released (manual end/reset), cup locked");
    }
}

// ---- persistence (settings + last devices + probe in NVS) ----
#define NVS_NS "dotv3"
#define NVS_MAGIC 0x56334D4B // "V3MK"
// v5.10 last connected CERA / DOT (address+name), separate blob so
// settings migration is untouched.
typedef struct {
    uint32_t magic;
    last_dev_t cera;
    last_dev_t dot;
} nvs_lastdev_t;
typedef struct { uint32_t magic; probe_result_t probe; } nvs_probe_t;
static nvs_probe_t s_nvs_probe; // static: ~9.5 KB, keep off task stacks
typedef struct {
    uint32_t magic;
    uint8_t auto_extract;     // default 1
    int16_t early_stop_tenths; // default 0, 0..50
    int16_t home_target_tenths; // v4.6 home target, default 360
    int16_t extract_s;        // v4.6 home/params extract time, default 22
    // v5 settings (appended; older blobs migrate with defaults)
    uint8_t brightness;       // 1..5, default 3
    uint8_t volume;           // 0..10, default 7
    uint8_t unit_oz;
    uint8_t pour_preweigh;
    uint8_t long_ok_return;
    uint8_t idle_return;
    int16_t stop_delay_s;     // default 8
    int16_t remind_tenths;    // default 300, 0 = off
    int16_t pour_dose_tenths; // default 150
    int16_t pour_ratio_tenths;// default 150 (1:15.0)
    int16_t auto_countdown_s; // v5.4 0..10, default 3
    int16_t cera_temp_set;    // v5.41 CERA home 水温 38..95, default 92
    int16_t cera_flow_set;    // v5.41 CERA home 流速 1..15, default 8
} nvs_settings_t;
// v5.4-v5.40 settings layout (no CERA temp/flow), for migration.
typedef struct {
    uint32_t magic;
    uint8_t auto_extract;
    int16_t early_stop_tenths;
    int16_t home_target_tenths;
    int16_t extract_s;
    uint8_t brightness;
    uint8_t volume;
    uint8_t unit_oz;
    uint8_t pour_preweigh;
    uint8_t long_ok_return;
    uint8_t idle_return;
    int16_t stop_delay_s;
    int16_t remind_tenths;
    int16_t pour_dose_tenths;
    int16_t pour_ratio_tenths;
    int16_t auto_countdown_s;
} nvs_settings_v540_t;
// v5.0-v5.3 settings layout, for one-time migration.
typedef struct {
    uint32_t magic;
    uint8_t auto_extract;
    int16_t early_stop_tenths;
    int16_t home_target_tenths;
    int16_t extract_s;
    uint8_t brightness;
    uint8_t volume;
    uint8_t unit_oz;
    uint8_t pour_preweigh;
    uint8_t long_ok_return;
    uint8_t idle_return;
    int16_t stop_delay_s;
    int16_t remind_tenths;
    int16_t pour_dose_tenths;
    int16_t pour_ratio_tenths;
} nvs_settings_v53_t;
// v4.6-v4.8 settings layout, for one-time migration.
typedef struct {
    uint32_t magic;
    uint8_t auto_extract;
    int16_t early_stop_tenths;
    int16_t home_target_tenths;
    int16_t extract_s;
} nvs_settings_v46_t;
// v4.5 settings layout, for one-time migration.
typedef struct {
    uint32_t magic;
    uint8_t auto_extract;
    int16_t early_stop_tenths;
} nvs_settings_v45_t;

// Migration dispatch is by blob size. v5.40 and v5.3 layouts pad to
// the same size, so the v5.40 branch runs first and its extra
// countdown field is clamped on load (a v5.3 blob's padding bytes
// can only yield a clamped 0..10 s countdown, nothing else moves).
_Static_assert(sizeof(nvs_settings_t) > sizeof(nvs_settings_v540_t) &&
               sizeof(nvs_settings_v540_t) >= sizeof(nvs_settings_v53_t) &&
               sizeof(nvs_settings_v53_t) > sizeof(nvs_settings_v46_t) &&
               sizeof(nvs_settings_v46_t) > sizeof(nvs_settings_v45_t),
               "NVS settings layout sizes regressed");
static int clampi(int v, int lo, int hi);
static void nvs_load_all(void)
{
    brew_set_stop_delay_ms(&s_brew, (uint32_t)s_set_stop_delay_s * 1000);
    nvs_handle_t h;
    // v5.13: recipes/curves deleted incl. stored data. Erase the old
    // "recipes" and "history" (stored curves) blobs on every boot so
    // nothing from <=v5.12 can come back; they are never read again.
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        bool erased = nvs_erase_key(h, "recipes") == ESP_OK;
        erased = (nvs_erase_key(h, "history") == ESP_OK) || erased;
        if (erased) {
            nvs_commit(h);
            ESP_LOGI(TAG, "stored recipes/history erased (v5.13)");
        }
        nvs_close(h);
    }
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(s_nvs_probe);
    if (nvs_get_blob(h, "probe", &s_nvs_probe, &len) == ESP_OK &&
        len == sizeof(s_nvs_probe) && s_nvs_probe.magic == NVS_MAGIC &&
        s_nvs_probe.probe.svc_count <= PROBE_MAX_SVC &&
        s_nvs_probe.probe.chr_count <= PROBE_MAX_CHR &&
        s_nvs_probe.probe.notif_count <= PROBE_MAX_NOTIF) {
        ble_probe_restore(&s_nvs_probe.probe);
        ESP_LOGI(TAG, "probe result restored: %s svc=%u notif=%lu",
                 s_nvs_probe.probe.dev_name, s_nvs_probe.probe.svc_count,
                 (unsigned long)s_nvs_probe.probe.notif_total);
    }
    nvs_settings_t nset;
    len = sizeof(nset);
    if (nvs_get_blob(h, "settings", &nset, &len) == ESP_OK &&
        len == sizeof(nset) && nset.magic == NVS_MAGIC) {
        s_auto_extract = nset.auto_extract != 0;
        s_early_stop_tenths = nset.early_stop_tenths;
        s_home_target_tenths = clampi(nset.home_target_tenths, 100, 800);
        s_cera_extract_s = clampi(nset.extract_s, 15, 60);
        s_set_brightness = clampi(nset.brightness, 1, 5);
        s_set_volume = clampi(nset.volume, 0, 10);
        s_set_unit_oz = nset.unit_oz != 0;
        s_set_pour_preweigh = nset.pour_preweigh != 0;
        s_set_long_ok_return = nset.long_ok_return != 0;
        s_set_idle_return = nset.idle_return != 0;
        s_set_stop_delay_s = clampi(nset.stop_delay_s, 0, 15);
        s_set_remind_tenths = clampi(nset.remind_tenths, 0, 600);
        s_pour_dose_tenths = clampi(nset.pour_dose_tenths, 50, 500);
        s_pour_ratio_tenths = clampi(nset.pour_ratio_tenths, 80, 250);
        s_auto_countdown_s = clampi(nset.auto_countdown_s, 0, 10);
        s_cera_temp_set = clampi(nset.cera_temp_set, 38, 95);
        s_cera_flow_set = clampi(nset.cera_flow_set, 1, 15);
    } else if ((len = sizeof(nvs_settings_v540_t),
                nvs_get_blob(h, "settings", &nset, &len)) == ESP_OK &&
               len == sizeof(nvs_settings_v540_t) &&
               nset.magic == NVS_MAGIC) {
        // v5.4-v5.40 blob shares leading fields; CERA temp/flow keep
        // their 92C / 8 defaults and persist from the next save on.
        s_auto_extract = nset.auto_extract != 0;
        s_early_stop_tenths = nset.early_stop_tenths;
        s_home_target_tenths = clampi(nset.home_target_tenths, 100, 800);
        s_cera_extract_s = clampi(nset.extract_s, 15, 60);
        s_set_brightness = clampi(nset.brightness, 1, 5);
        s_set_volume = clampi(nset.volume, 0, 10);
        s_set_unit_oz = nset.unit_oz != 0;
        s_set_pour_preweigh = nset.pour_preweigh != 0;
        s_set_long_ok_return = nset.long_ok_return != 0;
        s_set_idle_return = nset.idle_return != 0;
        s_set_stop_delay_s = clampi(nset.stop_delay_s, 0, 15);
        s_set_remind_tenths = clampi(nset.remind_tenths, 0, 600);
        s_pour_dose_tenths = clampi(nset.pour_dose_tenths, 50, 500);
        s_pour_ratio_tenths = clampi(nset.pour_ratio_tenths, 80, 250);
        s_auto_countdown_s = clampi(nset.auto_countdown_s, 0, 10);
    } else if ((len = sizeof(nvs_settings_v53_t),
                nvs_get_blob(h, "settings", &nset, &len)) == ESP_OK &&
               len == sizeof(nvs_settings_v53_t) &&
               nset.magic == NVS_MAGIC) {
        // v5.0-v5.3 blob shares leading fields; countdown default 3.
        s_auto_extract = nset.auto_extract != 0;
        s_early_stop_tenths = nset.early_stop_tenths;
        s_home_target_tenths = clampi(nset.home_target_tenths, 100, 800);
        s_cera_extract_s = clampi(nset.extract_s, 15, 60);
        s_set_brightness = clampi(nset.brightness, 1, 5);
        s_set_volume = clampi(nset.volume, 0, 10);
        s_set_unit_oz = nset.unit_oz != 0;
        s_set_pour_preweigh = nset.pour_preweigh != 0;
        s_set_long_ok_return = nset.long_ok_return != 0;
        s_set_idle_return = nset.idle_return != 0;
        s_set_stop_delay_s = clampi(nset.stop_delay_s, 0, 15);
        s_set_remind_tenths = clampi(nset.remind_tenths, 0, 600);
    } else if ((len = sizeof(nvs_settings_v46_t),
                nvs_get_blob(h, "settings", &nset, &len)) == ESP_OK &&
               len == sizeof(nvs_settings_v46_t) &&
               nset.magic == NVS_MAGIC) {
        // v4.6-v4.8 blob shares the leading fields; v5 settings keep
        // their defaults above.
        s_auto_extract = nset.auto_extract != 0;
        s_early_stop_tenths = nset.early_stop_tenths;
        s_home_target_tenths = clampi(nset.home_target_tenths, 100, 800);
        s_cera_extract_s = clampi(nset.extract_s, 15, 60);
    } else {
        nvs_settings_v45_t old;
        len = sizeof(old);
        if (nvs_get_blob(h, "settings", &old, &len) == ESP_OK &&
            len == sizeof(old) && old.magic == NVS_MAGIC) {
            s_auto_extract = old.auto_extract != 0;
            s_early_stop_tenths = old.early_stop_tenths;
        }
    }
    {
        nvs_lastdev_t ld;
        len = sizeof(ld);
        if (nvs_get_blob(h, "lastdev", &ld, &len) == ESP_OK &&
            len == sizeof(ld) && ld.magic == NVS_MAGIC) {
            s_last_cera = ld.cera;
            s_last_dot = ld.dot;
            s_last_cera.name[sizeof(s_last_cera.name) - 1] = '\0';
            s_last_dot.name[sizeof(s_last_dot.name) - 1] = '\0';
            if (s_last_dot.valid)
                ble_scale_set_last_peer(s_last_dot.addr,
                                        s_last_dot.addr_type);
            ESP_LOGI(TAG, "last devices: cera=%s dot=%s",
                     s_last_cera.valid ? s_last_cera.name : "-",
                     s_last_dot.valid ? s_last_dot.name : "-");
        }
    }
    if (s_early_stop_tenths < 0) s_early_stop_tenths = 0;
    if (s_early_stop_tenths > MAKE_EARLY_STOP_MAX_TENTHS)
        s_early_stop_tenths = MAKE_EARLY_STOP_MAX_TENTHS;
    nvs_close(h);
    make_set_auto_extract(&s_make, s_auto_extract);
    make_set_auto_countdown_s(&s_make, s_auto_countdown_s);
    make_set_early_stop_tenths(&s_make, s_early_stop_tenths);
    brew_set_stop_delay_ms(&s_brew, (uint32_t)s_set_stop_delay_s * 1000);
}

static void nvs_save_settings(void)
{
    make_set_auto_extract(&s_make, s_auto_extract);
    make_set_auto_countdown_s(&s_make, s_auto_countdown_s);
    make_set_early_stop_tenths(&s_make, s_early_stop_tenths);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_settings_t nset = { .magic = NVS_MAGIC,
                            .auto_extract = s_auto_extract ? 1 : 0,
                            .early_stop_tenths =
                                (int16_t)s_early_stop_tenths,
                            .home_target_tenths =
                                (int16_t)s_home_target_tenths,
                            .extract_s = (int16_t)s_cera_extract_s,
                            .brightness = (uint8_t)s_set_brightness,
                            .volume = (uint8_t)s_set_volume,
                            .unit_oz = s_set_unit_oz ? 1 : 0,
                            .pour_preweigh = s_set_pour_preweigh ? 1 : 0,
                            .long_ok_return =
                                s_set_long_ok_return ? 1 : 0,
                            .idle_return = s_set_idle_return ? 1 : 0,
                            .stop_delay_s = (int16_t)s_set_stop_delay_s,
                            .remind_tenths = (int16_t)s_set_remind_tenths,
                            .pour_dose_tenths = (int16_t)s_pour_dose_tenths,
                            .pour_ratio_tenths = (int16_t)s_pour_ratio_tenths,
                            .auto_countdown_s =
                                (int16_t)s_auto_countdown_s,
                            .cera_temp_set = (int16_t)s_cera_temp_set,
                            .cera_flow_set = (int16_t)s_cera_flow_set };
    esp_err_t e = nvs_set_blob(h, "settings", &nset, sizeof(nset));
    if (e == ESP_OK) e = nvs_commit(h);
    ESP_LOGI(TAG, "settings saved err=%d remind=%d dose=%d ratio=%d "
                  "cera_temp=%d cera_flow=%d",
             (int)e, s_set_remind_tenths, s_pour_dose_tenths,
             s_pour_ratio_tenths, s_cera_temp_set, s_cera_flow_set);
    nvs_close(h);
}

static void nvs_save_lastdev(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_lastdev_t ld = { .magic = NVS_MAGIC,
                         .cera = s_last_cera, .dot = s_last_dot };
    if (nvs_set_blob(h, "lastdev", &ld, sizeof(ld)) == ESP_OK)
        nvs_commit(h);
    nvs_close(h);
}

static void nvs_save_probe(void)
{
    if (!ble_probe_snapshot(&s_nvs_probe.probe)) return;
    s_nvs_probe.magic = NVS_MAGIC;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, "probe", &s_nvs_probe, sizeof(s_nvs_probe)) ==
        ESP_OK)
        nvs_commit(h);
    nvs_close(h);
}

// ---- beep (ES8311 via BSP): 1 = three tones, 2 = four ascending ----
static void beep_task(void *arg)
{
    (void)arg;
    static int16_t pcm[2400]; // 150 ms @16 kHz mono
    // v5.34: pre-init audio at task start, before BLE connects and
    // fragments the heap. Lazy init at the first reminder failed
    // with i2s DMA descriptor NO_MEM on device, so the target
    // reminder never sounded. Retry a few times; a later beep can
    // still retry if boot init failed.
    static bool audio_ready;
    for (int attempt = 0; attempt < 3 && !audio_ready; attempt++) {
        if (bsp_audio_init() == ESP_OK &&
            bsp_audio_set_format(16000, 16, 1) == ESP_OK) {
            audio_ready = true;
            ESP_LOGI(TAG, "audio pre-init ok attempt=%d free_heap=%lu",
                     attempt, (unsigned long)esp_get_free_heap_size());
        } else {
            ESP_LOGW(TAG, "audio pre-init failed attempt=%d "
                          "free_heap=%lu",
                     attempt, (unsigned long)esp_get_free_heap_size());
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
    uint8_t kind;
    for (;;) {
        if (xQueueReceive(s_beep_queue, &kind, portMAX_DELAY) != pdTRUE)
            continue;
        ESP_LOGI(TAG, "beep play kind=%d volume=%d audio_ready=%d", kind, s_set_volume, audio_ready);
        if (s_set_volume <= 0) continue; // muted in settings
        if (!audio_ready) {
            if (bsp_audio_init() != ESP_OK ||
                bsp_audio_set_format(16000, 16, 1) != ESP_OK) {
                ESP_LOGW(TAG, "audio init failed, beep skipped "
                              "free_heap=%lu",
                         (unsigned long)esp_get_free_heap_size());
                continue;
            }
            audio_ready = true;
        }
        bsp_audio_set_volume((uint8_t)(s_set_volume * 10));
        static const int tones3[3] = { 1568, 1568, 1568 };
        static const int tones4[4] = { 880, 1108, 1318, 1760 };
        const int *tones = kind == 2 ? tones4 : tones3;
        int count = kind == 2 ? 4 : 3;
        for (int k = 0; k < count; k++) {
            for (int i = 0; i < 2400; i++) {
                double t = (double)i / 16000.0;
                double env = i < 200 ? i / 200.0
                             : (i > 2200 ? (2400 - i) / 200.0 : 1.0);
                pcm[i] = (int16_t)(9000 * env *
                                   sin(2 * 3.14159265 * tones[k] * t));
            }
            bsp_audio_write(pcm, sizeof(pcm));
            vTaskDelay(pdMS_TO_TICKS(kind == 2 ? 40 : 90));
        }
    }
}

static void beep(void)
{
    uint8_t d = 1;
    (void)xQueueSend(s_beep_queue, &d, 0);
}

// Target-weight reminder: four ascending tones, once per brew.
static void beep_reminder(void)
{
    uint8_t d = 2;
    BaseType_t ok = xQueueSend(s_beep_queue, &d, 0);
    ESP_LOGI(TAG, "beep reminder queued=%d volume=%d", ok == pdTRUE,
             s_set_volume);
}

static void toast_dot(const char *text)
{
    snprintf(s_dot_toast, sizeof(s_dot_toast), "%s", text);
    s_dot_toast_until_ms = now_ms() + 3000;
}

static void apply_make_actions(uint32_t act)
{
    if (act & MAKE_ACT_TARE) scale_tare_auto("make cup");
    if (act & MAKE_ACT_BEEP) beep();
    if (act & MAKE_ACT_AUTO_EXTRACT) {
        // Countdown expired inside a user-started make: start brew.
        bool sent = cera_connected() && cera_start_brew();
        ESP_LOGI(TAG, "auto-extract countdown expired, brew sent=%d",
                 sent);
        toast(sent ? "自动开始萃取" : "自动萃取启动失败，请按●");
        if (s_mk_page == MK_HEATING) {
            s_mk_page = MK_STAGE;
            s_mk_chart_drawn = 0xFFFF;
        }
    }
    if (act & (MAKE_ACT_TARGET | MAKE_ACT_TIME)) {
        s_make_done_hold = true;
        s_mk_flash = true;
        s_mk_done_at_ms = now_ms();
        // Core safety: target weight OR extract-time limit stops the
        // real machine, whichever came first.
        s_mk_auto_stopped = cera_connected() && cera_stop();
        ESP_LOGI(TAG, "%s reached, auto-stop sent=%d",
                 (act & MAKE_ACT_TIME) ? "extract time" : "target",
                 s_mk_auto_stopped);
    }
    // v5.13: MAKE_ACT_SAVE_HISTORY ignored (stored curves deleted).
    if (s_make.phase == MAKE_DONE) s_make_done_hold = true;
    if (s_make.phase == MAKE_DONE && s_mk_page != MK_DONE &&
        (s_mk_page == MK_STAGE || s_mk_page == MK_HEATING)) {
        s_mk_page = MK_DONE;
        if (!s_mk_flash) s_mk_done_at_ms = now_ms();
    }
}

// v5.12 SAFETY: manual stop is absolute. Cancel the auto-extract
// countdown, end the make state machine, disarm dispense auto-stop,
// and cera_stop() voids every command queued before the stop
// (epoch in cera_control) so nothing can restart the machine after.
static void manual_stop_all(const char *where)
{
    ESP_LOGI(TAG, "manual stop (%s): cancelling countdown/make/"
                  "dispense + voiding queued commands", where);
    make_cancel_auto_extract(&s_make);
    s_dispense_active = false;
    if (s_make.phase >= MAKE_PREP && s_make.phase <= MAKE_EXTRACT)
        apply_make_actions(make_stop(&s_make, now_ms()));
    if (cera_connected()) cera_stop();
}

// ---- keys: CERA+/咖啡机 pages ----
// v5.39: manual end of a finished CERA extraction clears the
// scale-side auto-zero compensation offset; until then the done
// page keeps the final liquid weight.
static void make_done_hold_release(const char *where)
{
    if (!s_make_done_hold && !s_weight_offset_tenths) return;
    ESP_LOGI(TAG, "make done hold released (%s), offset=%ld cleared",
             where, (long)s_weight_offset_tenths);
    s_make_done_hold = false;
    s_weight_offset_tenths = 0;
}

static void mk_goto_home(void)
{
    if (ble_diag_active()) ble_diag_stop();
    if (s_cera_auto_wanted && !s_cera_auto_suppress)
        s_cera_auto_next_ms = 0; // back on home: reconnect promptly
    s_mk_page = MK_CERA_HOME;
    s_mk_flash = false;
    s_cera_adjust = false;
}

// Back from a make flow to the CERA+ home page.
static void mk_goto_origin(void)
{
    mk_goto_home();
}

static int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static void cera_home_key(bool click, bool lng, int up, int down, int ok)
{
    cera_snapshot_t cs;
    cera_snapshot(&cs);
    if (lng && down) {
        if (s_cera_adjust) s_cera_adjust = false;
        else if (s_cera_sel >= 6) s_cera_sel = 0; // menu/more -> home
        else goto_menu(); // home long-DOWN exits CERA+ to brew menu
        return;
    }
    if (!click) return;
    if (s_cera_adjust) {
        if (up || down) {
            int dir = up ? 1 : -1;
            if (s_cera_sel == 2)
                s_cera_temp_set = clampi(s_cera_temp_set + dir, 38, 95);
            else if (s_cera_sel == 3)
                s_cera_flow_set = clampi(s_cera_flow_set + dir, 1, 15);
            else if (s_cera_sel == 4)
                s_home_target_tenths = clampi(
                    s_home_target_tenths + dir * 5, 100, 800);
            else if (s_cera_sel == 5)
                s_cera_extract_s = clampi(s_cera_extract_s + dir, 15, 60);
        }
        if (ok) {
            s_cera_adjust = false;
            nvs_save_settings();
            if (cs.connected && s_cera_sel <= 3) {
                bool sent = s_cera_sel == 2
                                ? cera_set_temp_c(s_cera_temp_set)
                                : cera_set_flow_level(s_cera_flow_set);
                toast(sent ? "已下发到咖啡机" : "下发失败");
            } else {
                toast("已保存设置");
            }
        }
        return;
    }
    if (up) s_cera_sel = (s_cera_sel + 12) % 13;
    if (down) s_cera_sel = (s_cera_sel + 1) % 13;
    if (!ok) return;
    switch (s_cera_sel) {
    case 10: // connect / cancel / disconnect （菜单）
        if (cs.connected) {
            if (cs.running && !s_cera_disc_confirm) {
                s_cera_disc_confirm = true;
                toast("运行中，再按●断开");
            } else {
                s_cera_disc_confirm = false;
                s_cera_auto_suppress = true; // manual disconnect wins
                cera_disconnect();
                toast("已断开咖啡机");
            }
        } else if (cs.link_state == CERA_LINK_IDLE ||
                   cs.link_state == CERA_LINK_DISCONNECTED) {
            if (ble_probe_status() == PROBE_LIVE ||
                ble_probe_status() == PROBE_CONNECTING ||
                ble_probe_status() == PROBE_DISCOVERING) {
                ble_probe_stop();
                nvs_save_probe();
            }
            s_cera_auto_wanted = true;
            s_cera_auto_suppress = false;
            s_cera_auto_attempt_base = 0;
            s_cera_auto_try_last = true;
            toast(cera_connect_preferred() ? "正在连接咖啡机"
                                           : "连接启动失败");
        } else {
            s_cera_auto_suppress = true; // manual cancel wins
            cera_disconnect();
            toast("已取消连接");
        }
        break;
    case 2: case 3: case 4: case 5: // sliders / target / extract time
        s_cera_adjust = true;
        break;
    case 0: case 1: { // 加热萃取 / 直接萃取: one press, then fully automatic.
        // Settings are already on this page; pressing start tares the
        // cup on the DOT, pushes params, heats, auto-extracts at
        // temperature (countdown 0-10 s, any key cancels; switch in
        // 萃取设置, default on) and auto-stops at target weight /
        // extract time. Manual stop stays available on the stage page.
        ble_scale_snapshot_t ss;
        ble_scale_snapshot(&ss);
        if (!cs.connected) { toast("请先连接咖啡机"); break; }
        bool direct = s_cera_sel == 1; // 直接萃取: no heating
        // v5.11: only the same running mode is a manual stop. Pressing
        // 直接萃取 while heating (or 加热萃取 while dispensing) is a
        // mode switch: proceed, cera_control stops the current mode
        // first. Before, any running state swallowed the press as a
        // stop, so direct extract "did nothing" after heating.
        bool make_active = s_make.phase >= MAKE_HEATING &&
                           s_make.phase <= MAKE_EXTRACT;
        bool same_running = (cs.running || make_active) &&
            ((direct && cs.running_mode == CERA_BREW_EXTRACT_ONLY) ||
             (!direct && cs.running_mode != CERA_BREW_EXTRACT_ONLY));
        if (same_running) { // manual stop (no emergency-stop entry)
            manual_stop_all("home start key");
            toast("已停止");
            break;
        }
        if (cs.running)
            ESP_LOGI(TAG, "mode switch from running_mode=%d direct=%d",
                     (int)cs.running_mode, direct);
        // v5.9: scale is optional. Without it the make runs
        // time-only (extract_s auto-stop, manual stop, 液重 --).
        bool use_weight = scale_ready_snap(&ss, now_ms());
        if (!direct && s_cera_temp_set < 80) {
            toast("水温请设80度以上");
            break;
        }
        recipe_t r;
        memset(&r, 0, sizeof(r));
        snprintf(r.name, sizeof(r.name), "咖啡机萃取");
        r.temp_c = (int16_t)s_cera_temp_set;
        r.flow_ml_s_tenths = (int16_t)(s_cera_flow_set * 5 / 2);
        r.preinf_s = 0; // v5.13: no preset presoak/standstill
        r.pause_s = 0;
        r.extract_s = (int16_t)s_cera_extract_s;
        r.target_tenths = (int16_t)s_home_target_tenths;
        recipe_clamp(&r);
        make_done_hold_release("new extraction start");
        make_start_prep(&s_make, &r, now_ms());
        make_set_use_weight(&s_make, use_weight);
        s_mk_flash = false;
        s_mk_auto_stopped = false;
        s_temp_hist_n = 0;
        s_heat_ready_beeped = false;
        s_make_saw_running = false;
        bool zeroed_now = use_weight &&
                          scale_tare_auto(direct ? "direct start"
                                                 : "heating start");
        make_mark_cup_ready(&s_make); // user press = cup confirmed
        s_dispense_active = false; // mode switch supersedes dispense
        ESP_LOGI(TAG, "home start direct=%d use_weight=%d temp=%d "
                      "flow=%d pre=%d pause=%d extract=%ds",
                 direct, use_weight, r.temp_c, s_cera_flow_set,
                 r.preinf_s, r.pause_s, r.extract_s);
        // v5.13: presoak/standstill always 0 (presets deleted), so
        // both start buttons flow without a hidden pre-infusion wait.
        cera_push_params(r.temp_c, s_cera_flow_set, 0, 0,
                         recipe_ext_seconds(&r));
        if (direct) {
            // Extract-only mode (02): params set, no heating stage;
            // auto-stop at target weight / extract time still applies.
            cera_start_mode(CERA_BREW_EXTRACT_ONLY);
            make_begin_ex(&s_make, now_ms(), true);
            apply_make_actions(make_skip_heating(&s_make, now_ms()));
            s_mk_page = MK_STAGE;
            toast(use_weight ? "直接萃取·达目标自动停"
                             : "直接萃取·无秤按时间停");
        } else {
            cera_start_heating();
            apply_make_actions(make_begin_ex(&s_make, now_ms(), true));
            s_mk_page = MK_HEATING;
            toast(!use_weight
                      ? (s_auto_extract ? "加热中·无秤·到温自动萃取"
                                        : "加热中·无秤·到温按●")
                      : s_auto_extract
                            ? (zeroed_now ? "已归零加热·到温自动萃取"
                                          : "加热中·到温自动萃取")
                            : (zeroed_now ? "已归零加热·到温按●"
                                          : "加热中·到温按●"));
        }
        break;
    }
    case 6: // 空杯出水 -> confirm page （菜单）
        if (s_dispense_active) {
            manual_stop_all("menu dispense");
            toast("已停止出水");
        } else if (!cs.connected) {
            toast("请先连接咖啡机");
        } else {
            s_dispense_drain = false;
            s_dispense_target_g = 30;
            s_mk_page = MK_CERA_CONFIRM;
        }
        break;
    case 7: // 加热 toggle (user press = confirmation)
        if (!cs.connected) toast("请先连接咖啡机");
        else if (cs.running) {
            manual_stop_all("menu heat toggle");
            toast("已停机");
        } else {
            cera_set_temp_c(s_cera_temp_set);
            toast(cera_start_heating() ? "开始加热" : "加热启动失败");
        }
        break;
    case 8: // 萃取设置 (CERA+菜单）
        s_cera_psel = 0;
        s_cera_adjust = false;
        s_mk_page = MK_CERA_SETTINGS;
        break;
    case 9: // 设备扫描 （菜单）
        s_mk_scan_sel = 0;
        s_mk_return_home = true;
        s_mk_page = MK_SCAN;
        if (!cs.connected && cera_link_busy(cs.link_state))
            cera_disconnect(); // auto session yields to the scan page
        ble_diag_start(); // retried from mk_tick until session ends
        break;
    case 11: // 返回主页
        s_cera_sel = 0;
        break;
    case 12: // 冲煮菜单
        goto_menu();
        break;
    }
}

static void cera_settings_key(bool click, bool lng, int up, int down,
                              int ok)
{
    if (lng && down) {
        if (s_cera_adjust) s_cera_adjust = false;
        else s_mk_page = MK_CERA_HOME;
        return;
    }
    if (!click) return;
    if (s_cera_adjust) {
        if (up || down) {
            int dir = up ? 1 : -1;
            if (s_cera_psel == 0)
                s_auto_countdown_s = clampi(s_auto_countdown_s + dir,
                                            0, 10);
            else if (s_cera_psel == 2)
                s_early_stop_tenths = clampi(
                    s_early_stop_tenths + dir * 5, 0,
                    MAKE_EARLY_STOP_MAX_TENTHS);
        }
        if (ok) {
            s_cera_adjust = false;
            nvs_save_settings();
            toast("已保存设置");
        }
        return;
    }
    if (up) s_cera_psel = (s_cera_psel + 3) % 4;
    if (down) s_cera_psel = (s_cera_psel + 1) % 4;
    if (!ok) return;
    switch (s_cera_psel) {
    case 0: case 2: // 到温倒计时 / 提前停
        s_cera_adjust = true;
        break;
    case 1: // 加热完成自动萃取开关 (default on, NVS)
        s_auto_extract = !s_auto_extract;
        nvs_save_settings();
        toast(s_auto_extract ? "自动萃取：开" : "自动萃取：关");
        break;
    case 3: // 返回主页 (menu screen, sel stays on 萃取设置）
        s_mk_page = MK_CERA_HOME;
        break;
    }
}

static void mk_handle_key(const input_event_t *in, uint32_t now)
{
    bool click = in->event == BSP_BTN_CLICK;
    bool lng = in->event == BSP_BTN_LONG;
    if (!click && !lng) return;
    int up = in->btn == BSP_BTN_UP, down = in->btn == BSP_BTN_DOWN,
        ok = in->btn == BSP_BTN_OK;

    switch (s_mk_page) {
    case MK_HEATING:
        if (s_make.auto_countdown_active && !down) {
            // OK/UP cancels auto-extract, back to waiting for OK.
            // DOWN is a full manual stop (below), never just a cancel.
            make_cancel_auto_extract(&s_make);
            toast("已取消自动萃取");
            break;
        }
        if (click && ok) {
            // User confirms extraction start (heat+extract mode; the
            // machine runs its own presoak/standstill from settings).
            if (s_make.heating_hold && cera_connected())
                cera_start_brew();
            apply_make_actions(make_skip_heating(&s_make, now));
            s_mk_page = MK_STAGE;
            s_mk_chart_drawn = 0xFFFF;
        }
        if ((click || lng) && down) { // stop heating / cancel / back
            manual_stop_all("heating down");
            make_done_hold_release("heating manual end");
            mk_goto_origin();
        }
        break;
    case MK_STAGE:
        if (click && ok) { // manual stop, priority
            manual_stop_all("stage ok");
            if (s_make.phase == MAKE_DONE) {
                s_make_done_hold = true; // keep reading on done page
                s_mk_page = MK_DONE;
            } else {
                make_done_hold_release("stage manual end");
                mk_goto_origin();
            }
        }
        break;
    case MK_DONE:
        if ((click && ok) || (lng && down)) {
            make_done_hold_release("done manual end");
            mk_goto_origin();
        }
        break;
    case MK_SCAN: {
        ble_diag_dev_t devs[BLE_DIAG_MAX];
        int n = scan_nearby_devs(devs, BLE_DIAG_MAX);
        int total = n + 3; // last CERA / last DOT / probe / nearby
        if (click && down && s_mk_scan_sel < total - 1) s_mk_scan_sel++;
        if (click && up && s_mk_scan_sel > 0) s_mk_scan_sel--;
        if (click && ok) {
            if (s_mk_scan_sel == 0) { // last CERA: direct connect
                if (!s_last_cera.valid) {
                    toast("暂无上次咖啡机记录");
                } else if (cera_connected()) {
                    toast("咖啡机已连接");
                    s_cera_sel = 0;
                    s_mk_page = MK_CERA_HOME;
                } else {
                    ble_diag_stop();
                    s_cera_auto_wanted = true;
                    s_cera_auto_suppress = false;
                    s_cera_auto_try_last = true;
                    toast(cera_connect_preferred()
                              ? "正在连接上次咖啡机" : "直连启动失败");
                    s_cera_sel = 0;
                    s_mk_page = MK_CERA_HOME;
                }
            } else if (s_mk_scan_sel == 1) { // last DOT
                ble_scale_snapshot_t ss;
                ble_scale_snapshot(&ss);
                toast(!s_last_dot.valid ? "暂无上次泰摩秤记录"
                      : scale_ready_snap(&ss, now_ms()) ? "泰摩秤已连接"
                                                     : "泰摩秤自动连接中");
            } else if (s_mk_scan_sel == 2) { // review last probe
                s_probe_view = 0;
                s_probe_page = 0;
                s_probe_seen_rev = 0xFFFFFFFF;
                s_mk_page = MK_PROBE;
            } else if (s_mk_scan_sel - 3 < n) {
                // Any listed device may be picked manually; the CERA
                // handshake verifies it before any command.
                ble_diag_dev_t *d = &devs[s_mk_scan_sel - 3];
                ble_diag_stop();
                s_cera_auto_wanted = true;
                s_cera_auto_suppress = false;
                toast(cera_connect_addr(d->addr, d->addr_type, d->name)
                          ? "正在直连咖啡机" : "直连启动失败");
                s_cera_sel = 0;
                s_mk_page = MK_CERA_HOME;
            }
        }
        if (lng && up) {
            if (s_mk_scan_sel == 0 && s_last_cera.valid) {
                memset(&s_probe_dev, 0, sizeof(s_probe_dev));
                strncpy(s_probe_dev.name, s_last_cera.name,
                        sizeof(s_probe_dev.name) - 1);
                memcpy(s_probe_dev.addr, s_last_cera.addr, 6);
                s_probe_dev.addr_type = s_last_cera.addr_type;
                s_probe_dev.is_cera = true;
                s_probe_have_dev = true;
                s_mk_page = MK_PROBE_CONFIRM;
            } else if (s_mk_scan_sel >= 3 && s_mk_scan_sel - 3 < n) {
                s_probe_dev = devs[s_mk_scan_sel - 3];
                s_probe_have_dev = true;
                s_mk_page = MK_PROBE_CONFIRM;
            }
        }
        if (lng && down) {
            if (s_mk_from_dot) { s_mk_from_dot = false; goto_menu(); }
            else if (s_mk_return_home) {
                s_mk_return_home = false;
                s_cera_sel = 9; // back on 设备扫描 row
                mk_goto_home();
            } else mk_goto_home();
        }
        break;
    }
    case MK_PROBE_CONFIRM:
        if (click && ok && s_probe_have_dev) {
            cera_snapshot_t cs;
            cera_snapshot(&cs);
            if (cs.link_state != CERA_LINK_IDLE &&
                cs.link_state != CERA_LINK_DISCONNECTED) {
                // Control and probe are mutually exclusive.
                cera_disconnect();
                toast("已断开控制，再按●探");
                break;
            }
            s_probe_view = 0;
            s_probe_page = 0;
            s_probe_seen_rev = 0xFFFFFFFF;
            if (!ble_probe_start(&s_probe_dev))
                ESP_LOGW(TAG, "probe start failed");
            s_mk_page = MK_PROBE;
        }
        if (lng && down) {
            s_mk_page = MK_SCAN;
            ble_diag_start();
        }
        break;
    case MK_PROBE:
        if (click && down) s_probe_page++;
        if (click && up && s_probe_page > 0) s_probe_page--;
        if (click && ok) {
            s_probe_view = s_probe_view ? 0 : 1;
            s_probe_page = 0;
            s_probe_seen_rev = 0xFFFFFFFF;
        }
        if (lng && up && s_probe_have_dev) {
            probe_status_t pst = ble_probe_status();
            if (pst == PROBE_DISCONNECTED || pst == PROBE_ERROR ||
                pst == PROBE_IDLE) {
                s_probe_seen_rev = 0xFFFFFFFF;
                (void)ble_probe_start(&s_probe_dev);
            }
        }
        if (lng && down) {
            ble_probe_stop();
            nvs_save_probe();
            s_mk_page = MK_SCAN;
            s_mk_scan_sel = 0;
            ble_diag_start();
        }
        break;
    case MK_CERA_HOME:
        cera_home_key(click, lng, up, down, ok);
        break;
    case MK_CERA_SETTINGS:
        cera_settings_key(click, lng, up, down, ok);
        break;
    case MK_CERA_CONFIRM:
        if (click && up)
            s_dispense_target_g = clampi(s_dispense_target_g + 5, 10, 60);
        if (click && down)
            s_dispense_target_g = clampi(s_dispense_target_g - 5, 10, 60);
        if (click && ok) {
            // User confirmed cup/water; tare, then extract-only dispense.
            ble_scale_snapshot_t ss;
            ble_scale_snapshot(&ss);
            s_dispense_use_weight = scale_ready_snap(&ss, now);
            if (s_dispense_use_weight) scale_tare_auto("dispense");
            s_temp_hist_n = 0;
            // Empty-cup must flow immediately: push
            // presoak/standstill = 0 (ext backstop
            // 120 s; Passport stops by weight / 15 s timed / 60 s cap).
            // If another mode is running, cera_control stops it first.
            ESP_LOGI(TAG, "dispense start use_weight=%d target=%dg",
                     s_dispense_use_weight, s_dispense_target_g);
            cera_apply_settings(s_cera_flow_set, 0, 0, 120);
            if (cera_dispense_empty_cup()) {
                s_dispense_active = true;
                s_dispense_start_ms = now;
                toast(s_dispense_use_weight ? "出水中，达量自动停机"
                                            : "出水中，15秒自动停机");
            } else {
                toast("出水启动失败");
            }
            s_mk_page = MK_CERA_HOME;
        }
        if (lng && down) s_mk_page = MK_CERA_HOME;
        break;
    }
}

// ---- v5 navigation: DOT brew <-> brew menu <-> CERA+ control ----
// Hard screen switches only (v4.8: no fade while keys are unverified).
static void load_scale_screen(void)
{
    if (bsp_lvgl_lock(100)) {
        lv_screen_load(s_scr_scale);
        bsp_lvgl_unlock();
    }
}

static void goto_menu(void)
{
    make_done_hold_release("goto menu");
    make_cancel_auto_extract(&s_make);
    s_review = false;
    s_last_ok_click_ms = 0;
    s_dot_adjust = false;
    if (ble_diag_active()) ble_diag_stop();
    if (s_on_make &&
        (s_mk_page == MK_PROBE || s_mk_page == MK_PROBE_CONFIRM)) {
        ble_probe_stop();
        nvs_save_probe();
    }
    cera_auto_disarm();
    s_on_make = false;
    s_dot_page = DOT_MENU;
    s_dot_sel = s_brew.mode == BREW_MODE_ESPRESSO ? 1
                : s_brew.mode == BREW_MODE_POUROVER ? 2 : 3;
    load_scale_screen();
    ESP_LOGI(TAG, "goto brew menu");
}

static void goto_brew(brew_mode_t mode)
{
    s_weight_offset_tenths = 0; // v5.38: no offset across modes
    s_make_done_hold = false;
    s_review = false;
    s_dot_adjust = false;
    s_remind_fired = false;
    s_peak_flow_tenths = 0;
    if (s_brew.mode != mode || s_brew.phase == BREW_PHASE_DONE) {
        brew_set_mode(&s_brew, mode);
        // Unified lock: a cup already zeroed in another mode (e.g.
        // CERA start) must not auto-zero again here.
        s_brew.cup_zero_locked = s_cup_zero_locked;
    }
    brew_set_stop_delay_ms(&s_brew, (uint32_t)s_set_stop_delay_s * 1000);
    // v5.32: pour-over always starts by weighing the dose;
    // OK records it and tares into the brewing phase.
    cera_auto_disarm();
    s_on_make = false;
    s_dot_page = DOT_BREW;
    s_chart_drawn_count = 0xFFFF;
    load_scale_screen();
    ESP_LOGI(TAG, "goto brew mode=%d", (int)mode);
}

static void enter_cera(void)
{
    // v5.33: entering CERA does NOT clear target tare hold
    // v5.36: pour-over auto-tare block is scoped to pour-over;
    // leaving it for CERA restores CERA start tare.
    if (s_brew.mode == BREW_MODE_POUROVER)
        brew_set_mode(&s_brew, BREW_MODE_ESPRESSO);
    s_review = false;
    s_dot_adjust = false;
    s_on_make = true;
    s_mk_page = MK_CERA_HOME;
    cera_auto_arm(); // v5.10: scan/connect the machine automatically
    s_cera_sel = 0;
    s_cera_adjust = false;
    if (bsp_lvgl_lock(100)) {
        lv_screen_load(s_scr_make);
        bsp_lvgl_unlock();
    }
    ESP_LOGI(TAG, "enter CERA+ control");
}

static void dot_adjust_value(int dir)
{
    switch (s_dot_page) {
    case DOT_SET_DISPLAY:
        if (s_dot_sel == 0) {
            s_set_brightness = clampi(s_set_brightness + dir, 1, 5);
            apply_brightness(); // live preview
        } else if (s_dot_sel == 1) {
            s_set_volume = clampi(s_set_volume + dir, 0, 10);
        }
        break;
    case DOT_SET_BREW:
        if (s_dot_sel == 1) {
            s_set_stop_delay_s = clampi(s_set_stop_delay_s + dir, 0, 15);
            brew_set_stop_delay_ms(&s_brew,
                                   (uint32_t)s_set_stop_delay_s * 1000);
        } else if (s_dot_sel == 2) {
            s_set_remind_tenths = clampi(s_set_remind_tenths + dir * 5,
                                         0, 600);
        }
        break;
    default:
        break;
    }
}

static void dot_list_back(void)
{
    s_dot_adjust = false;
    switch (s_dot_page) {
    case DOT_MENU:
        s_dot_page = DOT_BREW;
        break;
    case DOT_SETTINGS:
        s_dot_page = DOT_MENU;
        s_dot_sel = 4;
        break;
    default: // settings sub-pages
        s_dot_page = DOT_SETTINGS;
        break;
    }
}

static void dot_list_ok(void)
{
    int sel = s_dot_sel;
    switch (s_dot_page) {
    case DOT_MENU:
        switch (sel) {
        case 0: enter_cera(); break;
        case 1: goto_brew(BREW_MODE_ESPRESSO); break;
        case 2: goto_brew(BREW_MODE_POUROVER); break;
        case 3: goto_brew(BREW_MODE_BASIC); break;
        case 4: s_dot_page = DOT_SETTINGS; s_dot_sel = 0; break;
        }
        break;
    case DOT_SETTINGS:
        if (sel == 6) { s_dot_page = DOT_MENU; s_dot_sel = 4; }
        else if (sel == 4) toast_dot("固件号 " FW_VERSION);
        else if (sel == 5) toast_dot("作者 咖啡山海");
        else {
            s_dot_page = (dot_page_t)(DOT_SET_DISPLAY + sel);
            s_dot_sel = 0;
        }
        break;
    case DOT_SET_DISPLAY:
        if (sel == 2) { s_dot_page = DOT_SETTINGS; s_dot_sel = 0; }
        else s_dot_adjust = true;
        break;
    case DOT_SET_BREW:
        if (sel == 0) {
            s_set_unit_oz = !s_set_unit_oz;
            nvs_save_settings();
            toast_dot(s_set_unit_oz ? "单位 oz" : "单位 g");
        } else if (sel == 3) {
            s_set_pour_preweigh = true; // v5.32: always weigh dose first
            toast_dot("手冲先称粉·●确定");
        } else if (sel == 4) {
            s_dot_page = DOT_SETTINGS; s_dot_sel = 1;
        } else {
            s_dot_adjust = true;
        }
        break;
    case DOT_SET_POWER:
        if (sel == 0) {
            char tb[32];
            if (s_passport_mv > 0)
                snprintf(tb, sizeof(tb), "本机 %d%% %dmV",
                         s_passport_soc, s_passport_mv);
            else
                snprintf(tb, sizeof(tb), "本机电量读不到");
            toast_dot(tb);
        } else if (sel == 1) {
            s_set_long_ok_return = !s_set_long_ok_return;
            nvs_save_settings();
        } else if (sel == 2) {
            s_set_idle_return = !s_set_idle_return;
            nvs_save_settings();
        } else {
            s_dot_page = DOT_SETTINGS; s_dot_sel = 2;
        }
        break;
    case DOT_SET_CONNECT:
        if (sel == 2) {
            s_mk_from_dot = true;
            s_on_make = true;
            s_mk_scan_sel = 0;
            s_mk_page = MK_SCAN;
            ble_diag_start();
            if (bsp_lvgl_lock(100)) {
                lv_screen_load(s_scr_make);
                bsp_lvgl_unlock();
            }
        } else if (sel == 3) {
            s_dot_page = DOT_SETTINGS; s_dot_sel = 3;
        } else {
            toast_dot(sel == 0 ? "DOT秤自动连接" : "CERA+在控制页连接");
        }
        break;
    default:
        break;
    }
}

// Keys on DOT list pages (menu/settings).
// Hints use symbols: ● = OK/confirm, ▲ = up, ▼ = down.
static void dot_list_key(const input_event_t *in)
{
    bool click = in->event == BSP_BTN_CLICK;
    bool lng = in->event == BSP_BTN_LONG;
    int up = in->btn == BSP_BTN_UP, down = in->btn == BSP_BTN_DOWN,
        ok = in->btn == BSP_BTN_OK;
    if (lng && down) {
        if (s_dot_adjust) {
            s_dot_adjust = false;
            nvs_save_settings();
        } else {
            dot_list_back();
        }
        return;
    }
    if (!click) return;
    if (s_dot_adjust) {
        if (up) { dot_adjust_value(+1); nvs_save_settings(); }
        if (down) { dot_adjust_value(-1); nvs_save_settings(); }
        if (ok) {
            s_dot_adjust = false;
            nvs_save_settings();
            if (s_dot_page == DOT_SET_DISPLAY && s_dot_sel == 1)
                beep(); // volume preview
            toast_dot("已保存设置");
        }
        return;
    }
    int count = dot_list_count(s_dot_page);
    if (up) s_dot_sel = (s_dot_sel + count - 1) % count;
    if (down) s_dot_sel = (s_dot_sel + 1) % count;
    if (ok) dot_list_ok();
}

// v4.7: press-to-act (v4.6) removed. Acting on PRESS and swallowing the
// following CLICK, combined with tightened BSP timings, left keys dead
// on device. Back to the v4.5 path: CLICK on release, LONG, DOUBLE.

static void handle_input(const input_event_t *in)
{
    s_key_handled_count++;
    s_last_key_ms = now_ms();
    ESP_LOGI(TAG, "key handled btn=%d ev=%d raw=%lu handled=%lu",
             (int)in->btn, (int)in->event,
             (unsigned long)s_key_raw_count,
             (unsigned long)s_key_handled_count);
    uint32_t now = now_ms();

    // Boot page: any key skips to the brew page.
    if (!s_on_make && s_dot_page == DOT_BOOT) {
        if (in->event == BSP_BTN_CLICK || in->event == BSP_BTN_LONG) {
            s_dot_page = DOT_BREW;
            load_scale_screen();
        }
        if (in->btn == BSP_BTN_OK && in->event == BSP_BTN_PRESS) {
            s_ok_held = true;
            s_ok_press_us = esp_timer_get_time();
        }
        if (in->btn == BSP_BTN_OK && in->event == BSP_BTN_RELEASE)
            s_ok_held = false;
        return;
    }

    if (in->btn == BSP_BTN_OK) {
        if (in->event == BSP_BTN_PRESS) {
            s_ok_held = true;
            s_ok_long_fired = false;
            s_ok_press_us = esp_timer_get_time();
            return;
        }
        if (in->event == BSP_BTN_RELEASE) {
            s_ok_held = false;
            return;
        }
        if (in->event == BSP_BTN_LONG) {
            // Long ● returns (setting, default on): menu/settings ->
            // brew page, CERA+ home -> menu, CERA+ sub-page -> home.
            // On the brew page it does nothing, so hold-● scale
            // power-off (2 s) still works there.
            if (!s_set_long_ok_return) return;
            if (!s_on_make && s_dot_page != DOT_BREW) {
                s_ok_long_fired = true; // no power-off for this hold
                if (s_dot_adjust) nvs_save_settings();
                s_dot_adjust = false;
                s_dot_page = DOT_BREW;
            } else if (s_on_make && s_mk_page == MK_CERA_HOME) {
                s_ok_long_fired = true;
                goto_menu();
            } else if (s_on_make && s_mk_page != MK_STAGE &&
                       s_mk_page != MK_HEATING) {
                s_ok_long_fired = true;
                mk_goto_home();
            }
            return;
        }
        if (in->event == BSP_BTN_DOUBLE) {
            if (s_ok_long_fired) return;
            if (!s_on_make && s_dot_page == DOT_BREW) {
                goto_menu();
            } else if (!s_on_make) {
                dot_list_key(in); // ignored (not click/long)
            } else {
                input_event_t click = { .btn = BSP_BTN_OK,
                                        .event = BSP_BTN_CLICK };
                mk_handle_key(&click, now);
            }
            return;
        }
        if (in->event == BSP_BTN_CLICK) {
            int64_t held_ms = (esp_timer_get_time() - s_ok_press_us) / 1000;
            if (s_ok_long_fired || held_ms >= 700) return;
            if (s_on_make) {
                s_last_ok_click_ms = 0;
                mk_handle_key(in, now);
                return;
            }
            if (s_dot_page != DOT_BREW) {
                dot_list_key(in);
                return;
            }
            // App-level double-click (700 ms) opens the brew menu;
            // the first click already did its context action (tare).
            if (s_last_ok_click_ms && now - s_last_ok_click_ms <= 700) {
                goto_menu();
                return;
            }
            s_last_ok_click_ms = now;
            if (s_review) s_review = false;
            else {
                brew_phase_t before = s_brew.phase;
                apply_actions(brew_key(&s_brew, BREW_KEY_PRIMARY,
                                       s_weight_tenths, now), false);
                target_hold_manual_check(before);
            }
        }
        return;
    }
    if (s_on_make) {
        mk_handle_key(in, now);
        return;
    }
    if (s_dot_page != DOT_BREW) {
        dot_list_key(in);
        return;
    }
    // DOT brew page: long ▼ opens the brew menu, long ▲ clears the
    // timer when paused / reviews the last curve otherwise.
    if (in->btn == BSP_BTN_DOWN && in->event == BSP_BTN_LONG) {
        goto_menu();
        return;
    }
    if (in->btn == BSP_BTN_UP && in->event == BSP_BTN_LONG) {
        if (!s_review && s_brew.phase == BREW_PHASE_PAUSED) {
            brew_phase_t before = s_brew.phase;
            apply_actions(brew_clear_time(&s_brew), false);
            target_hold_manual_check(before);
            s_chart_drawn_count = 0xFFFF;
        } else if (s_brew.last_done.valid) {
            s_review = !s_review;
            s_chart_drawn_count = 0xFFFF;
        }
        return;
    }
    if (in->event != BSP_BTN_CLICK) return;
    if (s_review) { s_review = false; return; }
    {
        brew_phase_t before = s_brew.phase;
        if (in->btn == BSP_BTN_UP)
            apply_actions(brew_key(&s_brew, BREW_KEY_UP,
                                   s_weight_tenths, now), false);
        else if (in->btn == BSP_BTN_DOWN)
            apply_actions(brew_key(&s_brew, BREW_KEY_DOWN,
                                   s_weight_tenths, now), false);
        target_hold_manual_check(before);
    }
}

static void input_task(void *arg)
{
    (void)arg;
    input_event_t in;
    for (;;) {
        if (xQueueReceive(s_input_queue, &in, portMAX_DELAY) == pdTRUE)
            handle_input(&in);
    }
}

static void on_key(bsp_btn_t btn, bsp_btn_ev_t ev, void *user)
{
    (void)user; // non-blocking: queue only
    s_key_raw_count++;
    s_key_last_btn = (int)btn;
    s_key_last_ev = (int)ev;
    ESP_LOGI(TAG, "key raw btn=%d ev=%d count=%lu mv=%d",
             (int)btn, (int)ev, (unsigned long)s_key_raw_count,
             (bsp_button_read_mv() / 100) * 100);
    input_event_t in = { .btn = btn, .event = ev };
    if (xQueueSend(s_input_queue, &in, 0) != pdTRUE)
        ESP_LOGW(TAG, "key queue full, event dropped btn=%d ev=%d",
                 (int)btn, (int)ev);
}

// Poll scale + machine snapshots and drive logic at 20 ms. The scale
// pushes a weight frame every 100 ms; gating brew_update on frames_ok
// ensures the state machine only sees real new frames.
static void logic_task(void *arg)
{
    (void)arg;
    uint32_t last_frames_ok = 0;
    uint32_t last_make_tick = 0;
    uint32_t probe_saved_rev = 0;
    uint32_t probe_last_save_ms = 0;
    for (;;) {
        uint32_t now = now_ms();
        uint32_t prev = ble_probe_revision();
        if (prev != probe_saved_rev && now - probe_last_save_ms >= 5000) {
            probe_status_t pst = ble_probe_status();
            if (pst == PROBE_LIVE || pst == PROBE_DISCONNECTED) {
                nvs_save_probe();
                probe_saved_rev = prev;
                probe_last_save_ms = now;
            }
        }
        ble_scale_snapshot_t snap;
        ble_scale_snapshot(&snap);
        bool new_frame = false;
        if (snap.scale.have_weight) {
            s_have_weight = true;
            // v5.27 real DOT: weight_raw is 0.1 g, flow_raw 0.01 g/s.
            new_frame = snap.scale.frames_ok != last_frames_ok;
            if (new_frame) last_frames_ok = snap.scale.frames_ok;
            int32_t raw_tenths = TM_WEIGHT_TENTHS(snap.scale.weight_raw);
            if (new_frame) {
                // v5.39: CERA direct AND heating extraction share
                // this: once extracting/done, a scale-side zero
                // after the pump stops must not wipe the reading.
                bool brew_ctx = !s_on_make &&
                    (s_target_no_auto_tare || s_brew.target_paused ||
                     s_brew.phase == BREW_PHASE_RUNNING ||
                     s_brew.phase == BREW_PHASE_PAUSED ||
                     s_brew.phase == BREW_PHASE_DONE);
                bool make_ctx = s_on_make &&
                    (s_make_done_hold ||
                     s_make.phase == MAKE_EXTRACT ||
                     s_make.phase == MAKE_DONE ||
                     s_mk_page == MK_DONE);
                int32_t prev_disp = s_prev_raw_tenths +
                                    s_weight_offset_tenths;
                int32_t new_offset = s_weight_offset_tenths;
                if (scale_offset_compensate(
                        s_prev_raw_tenths, raw_tenths,
                        s_weight_offset_tenths,
                        brew_ctx || make_ctx,
                        now - s_last_tare_ms, &new_offset)) {
                    s_weight_offset_tenths = new_offset;
                    if (make_ctx) s_make_done_hold = true;
                    ESP_LOGW(TAG, "scale-side auto-zero compensated "
                                  "prev=%ld raw=%ld offset=%ld mode=%d "
                                  "make=%d phase=%d",
                             (long)prev_disp, (long)raw_tenths,
                             (long)s_weight_offset_tenths,
                             (int)s_brew.mode, s_on_make,
                             (int)s_make.phase);
                }
                s_prev_raw_tenths = raw_tenths;
            }
            s_weight_tenths = raw_tenths + s_weight_offset_tenths;
            s_flow_tenths = TM_FLOW_TENTHS(snap.scale.flow_raw);
            // Unified auto-zero re-arm: cup taken away -> clear
            // negative weight against the tared cup.
            if (new_frame && s_cup_zero_locked &&
                !s_brew.target_paused && !s_target_no_auto_tare &&
                !s_make_done_hold &&
                s_weight_tenths <= -200) {
                s_cup_zero_locked = false;
                ESP_LOGI(TAG, "auto-zero re-armed (cup removed, w=%ld)",
                         (long)s_weight_tenths);
            }
            // v5.30: CERA home/PREP with a clear-negative empty
            // scale (connect default -56.3 g): zero + re-arm so the
            // first cup is detected at its real weight. Cooldown
            // avoids tare spam while the reading settles to ~0.
            if (s_on_make && new_frame && !s_dispense_active &&
                (s_make.phase == MAKE_IDLE ||
                 s_make.phase == MAKE_PREP) &&
                !s_brew.target_paused && !s_target_no_auto_tare &&
                !s_make_done_hold &&
                s_weight_tenths <= -200) {
                static uint32_t last_neg_tare_ms;
                if (now - last_neg_tare_ms >= 2000) {
                    last_neg_tare_ms = now;
                    if (scale_tare_send("CERA empty negative", true))
                        s_cup_zero_locked = false;
                    ESP_LOGI(TAG, "auto-zero empty scale (CERA, w=%ld)",
                             (long)s_weight_tenths);
                }
            }
            if (!s_on_make && !s_review && new_frame) {
                // v5.27: shared lock is authoritative (manual tare and
                // re-arm update it); sync brew_logic's copy each frame
                // so a stale inner lock cannot block or re-fire zero.
                s_brew.cup_zero_locked = s_cup_zero_locked;
                // v5.29 target weight: espresso = reminder weight,
                // pour-over = dose x ratio. Reaching it pauses the
                // timer in brew_logic; readings stay live. CERA
                // machine extraction is separate (key start, pump
                // stops at target liquid weight in make_logic).
                int32_t brew_target = 0;
                if (s_brew.mode == BREW_MODE_ESPRESSO)
                    brew_target = s_set_remind_tenths;
                else if (s_brew.mode == BREW_MODE_POUROVER) {
                    int32_t dose = s_brew.dose_tenths > 0
                                       ? s_brew.dose_tenths
                                       : s_pour_dose_tenths;
                    brew_target = dose * s_pour_ratio_tenths / 10;
                }
                brew_set_target_tenths(&s_brew, brew_target);
                uint32_t act = brew_update(&s_brew, s_weight_tenths,
                                           s_flow_tenths, now);
                if (act) apply_actions(act, true); // brew_update = auto
                // Flow-curve peak + target reached (four ascending
                // tones, once per brew; timer already paused).
                if (s_brew.phase == BREW_PHASE_RUNNING ||
                    s_brew.target_paused) {
                    if (s_flow_tenths > s_peak_flow_tenths)
                        s_peak_flow_tenths = s_flow_tenths;
                    if (s_brew.target_paused)
                        s_target_no_auto_tare = true;
                    if (s_brew.target_paused && !s_remind_fired) {
                        s_remind_fired = true;
                        beep_reminder();
                        toast_dot("已达目标·计时暂停");
                        ESP_LOGI(TAG, "target weight reached %ld, "
                                      "timer paused",
                                 (long)s_weight_tenths);
                    }
                } else if (s_brew.phase == BREW_PHASE_SETUP ||
                           s_brew.phase == BREW_PHASE_ARMED) {
                    s_remind_fired = false;
                    if (s_brew.phase == BREW_PHASE_SETUP)
                        s_peak_flow_tenths = 0;
                }
            }
        }

        cera_snapshot_t cs;
        cera_snapshot(&cs);

        // Temperature curve sampling while the machine runs / make runs.
        if (cs.connected && cs.water_temp_c >= 0 &&
            (cs.running || (s_on_make && s_make.phase >= MAKE_HEATING &&
                            s_make.phase <= MAKE_EXTRACT)) &&
            now - s_temp_hist_last_ms >= 500 &&
            s_temp_hist_n < TEMP_HIST_MAX) {
            s_temp_hist_last_ms = now;
            s_temp_hist[s_temp_hist_n++] = cs.water_temp_c;
        }

        // Empty-cup / drain auto-stop: by DOT weight, else timed.
        if (s_dispense_active) {
            uint32_t elapsed = now - s_dispense_start_ms;
            bool by_weight = s_dispense_use_weight && new_frame &&
                             s_weight_tenths >=
                                 s_dispense_target_g * 10;
            bool by_time = (!s_dispense_use_weight && elapsed >= 15000) ||
                           elapsed >= 60000; // hard cap
            if (by_weight || by_time) {
                cera_stop();
                s_dispense_active = false;
                if (by_weight) s_make_done_hold = true;
                beep();
                toast(by_weight ? "已达液重，已自动停机"
                                : "已到时，已自动停机");
                ESP_LOGI(TAG, "dispense auto-stop weight=%d elapsed=%lu",
                         by_weight, (unsigned long)elapsed);
            }
        }

        // Countdown safety: disconnect / abnormal state cancels it;
        // never auto-extract on a dead or unknown link.
        if (s_make.auto_countdown_active &&
            (!cs.connected || cs.disconnected_while_running ||
             (s_make.use_weight &&
              !scale_ready_snap(&snap, now)))) {
            make_cancel_auto_extract(&s_make);
            toast("已取消自动萃取");
        }

        // Real heating reached target: beep once. Auto-extract on
        // (default) + cup confirmed arms the countdown (scale not
        // required since v5.9); otherwise wait for OK as in v4.
        if (s_on_make && s_make.phase == MAKE_HEATING &&
            s_make.heating_hold && cs.connected &&
            !cs.disconnected_while_running &&
            cs.water_temp_c >= s_make.recipe.temp_c - 1 &&
            (!s_heat_ready_beeped ||
             (s_auto_extract && !s_make.auto_countdown_active))) {
            // v5.28: beep once, but keep trying to arm: if the cup
            // was lifted/replaced after reaching temp, cup_tared
            // re-confirms in make_update and the countdown must arm
            // then, not depend on another zero/press.
            bool first_ready = !s_heat_ready_beeped;
            s_heat_ready_beeped = true;
            if (first_ready) beep();
            if ((!s_make.use_weight ||
                 scale_ready_snap(&snap, now)) &&
                make_arm_auto_extract(&s_make, now)) {
                char tbuf[48];
                if (s_auto_countdown_s > 0)
                    snprintf(tbuf, sizeof(tbuf), "已到温，%d秒后自动萃取",
                             s_auto_countdown_s);
                else
                    snprintf(tbuf, sizeof(tbuf), "已到温，开始萃取");
                toast(tbuf);
                ESP_LOGI(TAG, "auto-extract countdown armed");
            } else if (first_ready) {
                toast("已到温，按●开始萃取");
            }
        }

        if (s_on_make && s_make.phase >= MAKE_PREP &&
            s_make.phase <= MAKE_EXTRACT) {
            bool tick = now - last_make_tick >= 100;
            if (new_frame || (tick && s_make.phase != MAKE_PREP)) {
                last_make_tick = now;
                uint32_t act = make_update(
                    &s_make,
                    s_make.use_weight ? s_weight_tenths : 0,
                    s_make.use_weight ? s_flow_tenths : 0, now);
                if (act) apply_make_actions(act);
                else if (s_make.phase == MAKE_DONE &&
                         s_mk_page == MK_STAGE) {
                    s_mk_page = MK_DONE;
                    s_mk_done_at_ms = now;
                }
                if (s_make.phase > MAKE_HEATING &&
                    s_mk_page == MK_HEATING) {
                    s_mk_page = MK_STAGE; // simulated heating finished
                    s_mk_chart_drawn = 0xFFFF;
                }
            }
            // Machine stopped by itself mid-extraction (its ext timer):
            // finish the make instead of waiting for target weight.
            if (s_make.phase == MAKE_EXTRACT && cs.connected) {
                if (cs.running) {
                    s_make_saw_running = true;
                    s_make_idle_since_ms = 0;
                } else if (s_make_saw_running) {
                    if (!s_make_idle_since_ms) s_make_idle_since_ms = now;
                    if (now - s_make_idle_since_ms >= 2000) {
                        s_make_saw_running = false;
                        toast("机器已停止");
                        apply_make_actions(make_stop(&s_make, now));
                    }
                }
            }
        }
        ble_scale_tick();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// Passport own battery: init the CW2017 fuel gauge and poll SOC/mV
// into the cache the UI reads. Init may block up to ~5 s waiting for
// the first SOC, hence its own task at priority 2 (below input/logic
// and LVGL). Failure degrades to "本机--" and init is retried.
static void battery_task(void *arg)
{
    (void)arg;
    esp_err_t err = bsp_battery_init();
    ESP_LOGI(TAG, "passport battery init err=%d soc=%d mv=%d",
             (int)err, bsp_battery_soc(), bsp_battery_mv());
    int last_soc = -2;
    uint32_t retry_ms = 0;
    for (;;) {
        int soc = bsp_battery_soc();
        int mv = bsp_battery_mv();
        if (soc >= 0) s_passport_soc = soc;
        if (mv > 0) s_passport_mv = mv;
        if (soc != last_soc) {
            last_soc = soc;
            ESP_LOGI(TAG, "passport battery soc=%d%% mv=%d", soc, mv);
        }
        if (soc < 0 && now_ms() >= retry_ms) {
            retry_ms = now_ms() + 30000;
            err = bsp_battery_init();
            ESP_LOGI(TAG, "passport battery re-init err=%d", (int)err);
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Timemore DOT + CERA58 control %s starting, "
                  "reset_reason=%d free_heap=%lu", FW_VERSION,
             (int)esp_reset_reason(),
             (unsigned long)esp_get_free_heap_size());
    ble_scale_early_init(); // lock before NVS probe restore / UI timers
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_LOGI(TAG, "stage: NVS ok");

    brew_init(&s_brew);
    brew_set_mode(&s_brew, BREW_MODE_ESPRESSO); // video: espresso standby
    make_init(&s_make);
    nvs_load_all(); // saved auto-extract / target / extract settings
    cera_init();
    ESP_LOGI(TAG, "stage: state + settings ok");

    if (bsp_display_init() != ESP_OK || !bsp_lvgl_init()) {
        ESP_LOGE(TAG, "display/LVGL init failed");
        return;
    }
    apply_brightness(); // from settings (default 3/5)
    ESP_LOGI(TAG, "stage: display ok");

    s_dot_page = DOT_BOOT;
    s_boot_until_ms = now_ms() + 1600;
    s_last_key_ms = now_ms();
    if (bsp_lvgl_lock(1000)) {
        build_ui();
        build_make_ui();
        build_boot_ui();
        lv_screen_load(s_scr_boot); // TIMEMORE DOT boot page, then brew
        // v5.6: create the UI timers NOW, before button/BLE init.
        // In v5.0-v5.4 they were created last, so anything blocking
        // in button/BLE init left the boot page with no tick, no
        // diag line and no way out. The ble lock already exists
        // (ble_scale_early_init), so an early tick is safe (v4.3).
        lv_timer_t *t1 = lv_timer_create(ui_tick, 50, NULL); // v5.17 key/UI response
        lv_timer_t *t2 = lv_timer_create(mk_tick, 100, NULL);
        ESP_LOGI(TAG, "stage: UI built, timers ui=%p mk=%p",
                 (void *)t1, (void *)t2);
        bsp_lvgl_unlock();
    } else {
        ESP_LOGE(TAG, "LVGL lock failed building UI");
    }
    boot_watchdog_start(); // independent of LVGL timers/input/BLE

    s_input_queue = xQueueCreate(16, sizeof(input_event_t));
    s_beep_queue = xQueueCreate(8, sizeof(uint8_t));
    xTaskCreate(input_task, "input", 8192, NULL, 5, NULL);
    xTaskCreate(beep_task, "beep", 6144, NULL, 3, NULL);
    ESP_LOGI(TAG, "stage: input/beep tasks ok");
    esp_err_t btn_err = bsp_button_init(on_key, NULL);
    if (btn_err != ESP_OK)
        ESP_LOGE(TAG, "button init failed: %s", esp_err_to_name(btn_err));
    ESP_LOGI(TAG, "stage: button init done err=%d", (int)btn_err);

    esp_err_t ble_err = ble_scale_start();
    if (ble_err != ESP_OK)
        ESP_LOGE(TAG, "BLE start failed: %s", esp_err_to_name(ble_err));
    ESP_LOGI(TAG, "stage: BLE start done err=%d", (int)ble_err);
    xTaskCreate(logic_task, "logic", 6144, NULL, 4, NULL);
    // Passport battery last: CW2017 init can wait seconds for the
    // first SOC calculation, so it runs in its own low-priority task
    // and never delays UI timers, buttons or BLE startup.
    xTaskCreate(battery_task, "battery", 4096, NULL, 2, NULL);

    ESP_LOGI(TAG, "startup complete, free_heap=%lu",
             (unsigned long)esp_get_free_heap_size());
}


//  Slave 3 Firmware — CYD (ESP32-2432S028R)  |  LVGL Display Node
//  Board        : ESP32-2432S028R (Cheap Yellow Display)
//  I2C Slave    : address 0x12  |  SDA=GPIO27  SCL=GPIO26
//  Display      : ILI9341 320x240 via TFT_eSPI
//  Touch        : XPT2046
//  LVGL         : v9.4.0
//
//  Screens:
//    Screen 1 — Home: title, Slave 1 / Slave 2 buttons, DB status indicators
//    Screen 2 — Slave 1 (SGP30): eCO2 value, arc gauge, status, min/max
//    Screen 3 — Slave 2 (PAS CO2): CO2 value, arc gauge, status, min/max
//
//  I2C Protocol (6 bytes from Pi):
//    [eCO2_H] [eCO2_L] [CO2_H] [CO2_L] [db_status] [checksum]
//    db_status bits: 0=ThingSpeak, 1=AdafruitIO, 2=MongoDB
//    checksum = XOR of first 5 bytes


#include <Arduino.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <lvgl.h>
#include "driver/i2c.h"

//  I2C Slave config 
#define SLAVE_ADDR     0x12
#define I2C_SDA        27
#define I2C_SCL        26
#define I2C_PORT       I2C_NUM_0
#define I2C_BUF_SIZE   128
#define PACKET_SIZE    6

//  Touch config 
#define TOUCH_CS       33
#define TOUCH_IRQ      36

//  Display config 
#define SCREEN_WIDTH   320
#define SCREEN_HEIGHT  240

//  Colours (LVGL hex) 
#define COL_BG         0x0B0F1A
#define COL_SURFACE    0x111827
#define COL_SURFACE2   0x1A2235
#define COL_BORDER     0x1E2A3A
#define COL_TEXT       0xE8EDF5
#define COL_MUTED      0x6B7A99
#define COL_TEAL       0x00C9A7   // Slave 1 accent
#define COL_VIOLET     0x7C6BFF   // Slave 2 accent
#define COL_WARN       0xF5A623
#define COL_DANGER     0xFF4D6D
#define COL_OK         0x00C9A7
#define COL_ERROR      0x888888

//  Global sensor data 
volatile uint16_t g_eco2       = 0;
volatile uint16_t g_co2        = 0;
volatile uint8_t  g_db_status  = 0;   // bits: 0=TS, 1=AIO, 2=Mongo
volatile bool     g_data_ready = false;
uint16_t s1_min = 65535, s1_max = 0;
uint16_t s2_min = 65535, s2_max = 0;
uint32_t last_data_ms = 0;            // timestamp of last I2C packet

//  TFT + Touch 
TFT_eSPI         tft;
XPT2046_Touchscreen touch(TOUCH_CS, TOUCH_IRQ);

//  LVGL draw buffer 
static lv_display_t   *disp;
static lv_indev_t     *indev;
static const uint32_t  BUF_PIXELS = SCREEN_WIDTH * 20;
static lv_color_t      draw_buf[BUF_PIXELS];

//  LVGL screens 
static lv_obj_t *scr_home  = nullptr;
static lv_obj_t *scr_s1    = nullptr;
static lv_obj_t *scr_s2    = nullptr;

//  LVGL live widgets 
// Home screen
static lv_obj_t *lbl_ts, *lbl_aio, *lbl_mongo, *lbl_last_update;

// Slave 1 screen
static lv_obj_t *lbl_s1_val, *lbl_s1_unit, *lbl_s1_status;
static lv_obj_t *lbl_s1_min, *lbl_s1_max;
static lv_obj_t *arc_s1;

// Slave 2 screen
static lv_obj_t *lbl_s2_val, *lbl_s2_unit, *lbl_s2_status;
static lv_obj_t *lbl_s2_min, *lbl_s2_max;
static lv_obj_t *arc_s2;

//  Forward declarations 
void build_home_screen();
void build_s1_screen();
void build_s2_screen();
void update_displays();
static void btn_s1_cb(lv_event_t *e);
static void btn_s2_cb(lv_event_t *e);
static void btn_back_cb(lv_event_t *e);

// 
//  LVGL display flush callback
// 
static void disp_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    uint32_t w = area->x2 - area->x1 + 1;
    uint32_t h = area->y2 - area->y1 + 1;
    tft.startWrite();
    tft.setAddrWindow(area->x1, area->y1, w, h);
    tft.pushColors((uint16_t *)px_map, w * h, true);
    tft.endWrite();
    lv_display_flush_ready(disp);
}

// 
//  LVGL touch read callback
// 
static void touch_read(lv_indev_t *indev, lv_indev_data_t *data) {
    if (touch.tirqTouched() && touch.touched()) {
        TS_Point p = touch.getPoint();
        // Map XPT2046 raw coords to screen pixels (CYD v1/v2 landscape)
        int16_t x = map(p.x, 200, 3900, 0, SCREEN_WIDTH  - 1);
        int16_t y = map(p.y, 200, 3900, 0, SCREEN_HEIGHT - 1);
        x = constrain(x, 0, SCREEN_WIDTH  - 1);
        y = constrain(y, 0, SCREEN_HEIGHT - 1);
        data->point.x = x;
        data->point.y = y;
        data->state   = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

// 
//  LVGL tick callback
// 
static uint32_t lv_tick_cb() { return millis(); }

// 
//  Helper: make a styled card background
// 
lv_obj_t* make_card(lv_obj_t *parent, int x, int y, int w, int h) {
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, lv_color_hex(COL_SURFACE), 0);
    lv_obj_set_style_border_color(card, lv_color_hex(COL_BORDER), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 10, 0);
    lv_obj_set_style_pad_all(card, 8, 0);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    return card;
}

// 
//  Helper: make a label
// 
lv_obj_t* make_label(lv_obj_t *parent, const char *txt, const lv_font_t *font,
                      lv_color_t col, lv_align_t align, int x, int y) {
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_font(lbl, font, 0);
    lv_obj_set_style_text_color(lbl, col, 0);
    lv_obj_align(lbl, align, x, y);
    return lbl;
}

// 
//  Helper: DB status dot colour
// 
lv_color_t db_color(bool live) {
    return live ? lv_color_hex(COL_OK) : lv_color_hex(COL_ERROR);
}

// 
//  Helper: status string and colour for a CO2 reading
// 
struct StatusInfo { const char *text; lv_color_t color; };

StatusInfo get_status_s1(uint16_t v) {
    if (v >= 2000) return {"DANGER",  lv_color_hex(COL_DANGER)};
    if (v >= 1000) return {"WARNING", lv_color_hex(COL_WARN)};
    return               {"NORMAL",  lv_color_hex(COL_TEAL)};
}

StatusInfo get_status_s2(uint16_t v) {
    if (v == 65535) return {"SENSOR ERR", lv_color_hex(COL_ERROR)};
    if (v >= 2000)  return {"DANGER",     lv_color_hex(COL_DANGER)};
    if (v >= 1000)  return {"WARNING",    lv_color_hex(COL_WARN)};
    return                 {"NORMAL",     lv_color_hex(COL_VIOLET)};
}

// 
//  Button callbacks
// 
static void btn_s1_cb(lv_event_t *e) {
    lv_scr_load_anim(scr_s1, LV_SCR_LOAD_ANIM_MOVE_LEFT, 200, 0, false);
}
static void btn_s2_cb(lv_event_t *e) {
    lv_scr_load_anim(scr_s2, LV_SCR_LOAD_ANIM_MOVE_LEFT, 200, 0, false);
}
static void btn_back_cb(lv_event_t *e) {
    lv_scr_load_anim(scr_home, LV_SCR_LOAD_ANIM_MOVE_RIGHT, 200, 0, false);
}

// 
//  Helper: create a styled button
// 
lv_obj_t* make_btn(lv_obj_t *parent, const char *txt, lv_color_t accent,
                   int x, int y, int w, int h, lv_event_cb_t cb) {
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_bg_color(btn, accent, 0);
    lv_obj_set_style_bg_color(btn, lv_color_darken(accent, 40), LV_STATE_PRESSED);
    lv_obj_set_style_radius(btn, 8, 0);
    lv_obj_set_style_border_width(btn, 0, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, nullptr);

    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
    lv_obj_center(lbl);
    return btn;
}

// 
//  Build Screen 1 — Home
// 
void build_home_screen() {
    scr_home = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(scr_home, lv_color_hex(COL_BG), 0);
    lv_obj_clear_flag(scr_home, LV_OBJ_FLAG_SCROLLABLE);

    //  Title bar 
    lv_obj_t *title_bar = lv_obj_create(scr_home);
    lv_obj_set_pos(title_bar, 0, 0);
    lv_obj_set_size(title_bar, 320, 44);
    lv_obj_set_style_bg_color(title_bar, lv_color_hex(COL_SURFACE), 0);
    lv_obj_set_style_border_width(title_bar, 0, 0);
    lv_obj_set_style_radius(title_bar, 0, 0);
    lv_obj_clear_flag(title_bar, LV_OBJ_FLAG_SCROLLABLE);

    make_label(title_bar, "I2C SENSOR SYSTEM",
               &lv_font_montserrat_20, lv_color_hex(COL_TEXT),
               LV_ALIGN_LEFT_MID, 12, 0);
    make_label(title_bar, " ",
               &lv_font_montserrat_14, lv_color_hex(COL_MUTED),
               LV_ALIGN_RIGHT_MID, -12, 0);

    //  Slave buttons 
    lv_obj_t *btn_lbl1 = lv_obj_create(scr_home);
    lv_obj_set_pos(btn_lbl1, 8, 52);
    lv_obj_set_size(btn_lbl1, 148, 90);
    lv_obj_set_style_bg_color(btn_lbl1, lv_color_hex(0x003D30), 0);
    lv_obj_set_style_border_color(btn_lbl1, lv_color_hex(COL_TEAL), 0);
    lv_obj_set_style_border_width(btn_lbl1, 1, 0);
    lv_obj_set_style_radius(btn_lbl1, 10, 0);
    lv_obj_clear_flag(btn_lbl1, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(btn_lbl1, btn_s1_cb, LV_EVENT_CLICKED, nullptr);

    make_label(btn_lbl1, "SLAVE 1",
               &lv_font_montserrat_22, lv_color_hex(COL_TEAL),
               LV_ALIGN_TOP_MID, 0, 8);
    make_label(btn_lbl1, "SGP30 Sensor",
               &lv_font_montserrat_14, lv_color_hex(COL_MUTED),
               LV_ALIGN_CENTER, 0, 4);
    make_label(btn_lbl1, "eCO2  ",
               &lv_font_montserrat_14, lv_color_hex(COL_MUTED),
               LV_ALIGN_BOTTOM_MID, 0, -8);

    lv_obj_t *btn_lbl2 = lv_obj_create(scr_home);
    lv_obj_set_pos(btn_lbl2, 164, 52);
    lv_obj_set_size(btn_lbl2, 148, 90);
    lv_obj_set_style_bg_color(btn_lbl2, lv_color_hex(0x1A1540), 0);
    lv_obj_set_style_border_color(btn_lbl2, lv_color_hex(COL_VIOLET), 0);
    lv_obj_set_style_border_width(btn_lbl2, 1, 0);
    lv_obj_set_style_radius(btn_lbl2, 10, 0);
    lv_obj_clear_flag(btn_lbl2, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(btn_lbl2, btn_s2_cb, LV_EVENT_CLICKED, nullptr);

    make_label(btn_lbl2, "SLAVE 2",
               &lv_font_montserrat_22, lv_color_hex(COL_VIOLET),
               LV_ALIGN_TOP_MID, 0, 8);
    make_label(btn_lbl2, "pasCO2 Sensor",
               &lv_font_montserrat_14, lv_color_hex(COL_MUTED),
               LV_ALIGN_CENTER, 0, 4);
    make_label(btn_lbl2, "CO2",
               &lv_font_montserrat_14, lv_color_hex(COL_MUTED),
               LV_ALIGN_BOTTOM_MID, 0, -8);

    //  Databases card 
    lv_obj_t *db_card = make_card(scr_home, 8, 150, 304, 80);

    make_label(db_card, "DATABASES",
               &lv_font_montserrat_14, lv_color_hex(COL_MUTED),
               LV_ALIGN_TOP_LEFT, 0, 0);

    // ThingSpeak
    lv_obj_t *dot_ts = lv_obj_create(db_card);
    lv_obj_set_size(dot_ts, 8, 8);
    lv_obj_set_style_radius(dot_ts, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(dot_ts, 0, 0);
    lv_obj_set_pos(dot_ts, 0, 22);
    lv_obj_set_style_bg_color(dot_ts, lv_color_hex(COL_ERROR), 0);

    make_label(db_card, "ThingSpeak",
               &lv_font_montserrat_14, lv_color_hex(COL_TEXT),
               LV_ALIGN_TOP_LEFT, 14, 18);
    lbl_ts = lv_label_create(db_card);
    lv_label_set_text(lbl_ts, "---");
    lv_obj_set_style_text_font(lbl_ts, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_ts, lv_color_hex(COL_ERROR), 0);
    lv_obj_align(lbl_ts, LV_ALIGN_TOP_RIGHT, 0, 18);

    // AdafruitIO
    lv_obj_t *dot_aio = lv_obj_create(db_card);
    lv_obj_set_size(dot_aio, 8, 8);
    lv_obj_set_style_radius(dot_aio, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(dot_aio, 0, 0);
    lv_obj_set_pos(dot_aio, 0, 40);
    lv_obj_set_style_bg_color(dot_aio, lv_color_hex(COL_ERROR), 0);

    make_label(db_card, "AdafruitIO",
               &lv_font_montserrat_14, lv_color_hex(COL_TEXT),
               LV_ALIGN_TOP_LEFT, 14, 36);
    lbl_aio = lv_label_create(db_card);
    lv_label_set_text(lbl_aio, "---");
    lv_obj_set_style_text_font(lbl_aio, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_aio, lv_color_hex(COL_ERROR), 0);
    lv_obj_align(lbl_aio, LV_ALIGN_TOP_RIGHT, 0, 36);

    // MongoDB
    lv_obj_t *dot_mg = lv_obj_create(db_card);
    lv_obj_set_size(dot_mg, 8, 8);
    lv_obj_set_style_radius(dot_mg, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(dot_mg, 0, 0);
    lv_obj_set_pos(dot_mg, 0, 58);
    lv_obj_set_style_bg_color(dot_mg, lv_color_hex(COL_ERROR), 0);

    make_label(db_card, "MongoDB Atlas",
               &lv_font_montserrat_14, lv_color_hex(COL_TEXT),
               LV_ALIGN_TOP_LEFT, 14, 54);
    lbl_mongo = lv_label_create(db_card);
    lv_label_set_text(lbl_mongo, "---");
    lv_obj_set_style_text_font(lbl_mongo, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_mongo, lv_color_hex(COL_ERROR), 0);
    lv_obj_align(lbl_mongo, LV_ALIGN_TOP_RIGHT, 0, 54);

    // Last updated
    lbl_last_update = lv_label_create(scr_home);
    lv_label_set_text(lbl_last_update, "Waiting for data...");
    lv_obj_set_style_text_font(lbl_last_update, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_last_update, lv_color_hex(COL_MUTED), 0);
    lv_obj_align(lbl_last_update, LV_ALIGN_BOTTOM_MID, 0, 0);
}

// 
//  Build Sensor Screen (shared structure for S1 and S2)
// 
void build_sensor_screen(lv_obj_t **scr, const char *title, const char *sensor_name,
                         const char *unit_str, lv_color_t accent,
                         lv_obj_t **lbl_val, lv_obj_t **lbl_unit,
                         lv_obj_t **lbl_status, lv_obj_t **lbl_min,
                         lv_obj_t **lbl_max, lv_obj_t **arc) {

    *scr = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(*scr, lv_color_hex(COL_BG), 0);
    lv_obj_clear_flag(*scr, LV_OBJ_FLAG_SCROLLABLE);

    //  Header bar 
    lv_obj_t *hbar = lv_obj_create(*scr);
    lv_obj_set_pos(hbar, 0, 0);
    lv_obj_set_size(hbar, 320, 40);
    lv_obj_set_style_bg_color(hbar, lv_color_hex(COL_SURFACE), 0);
    lv_obj_set_style_border_width(hbar, 0, 0);
    lv_obj_set_style_radius(hbar, 0, 0);
    lv_obj_clear_flag(hbar, LV_OBJ_FLAG_SCROLLABLE);

    // Back button
    lv_obj_t *back = lv_button_create(hbar);
    lv_obj_set_size(back, 60, 28);
    lv_obj_align(back, LV_ALIGN_LEFT_MID, 4, 0);
    lv_obj_set_style_bg_color(back, lv_color_hex(COL_SURFACE2), 0);
    lv_obj_set_style_border_color(back, lv_color_hex(COL_BORDER), 0);
    lv_obj_set_style_border_width(back, 1, 0);
    lv_obj_set_style_radius(back, 6, 0);
    lv_obj_set_style_shadow_width(back, 0, 0);
    lv_obj_add_event_cb(back, btn_back_cb, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *back_lbl = lv_label_create(back);
    lv_label_set_text(back_lbl, LV_SYMBOL_LEFT " Back");
    lv_obj_set_style_text_font(back_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(back_lbl, lv_color_hex(COL_TEXT), 0);
    lv_obj_center(back_lbl);

    make_label(hbar, title, &lv_font_montserrat_14,
               lv_color_hex(COL_TEXT), LV_ALIGN_CENTER, 20, 0);
    make_label(hbar, sensor_name, &lv_font_montserrat_14,
               accent, LV_ALIGN_RIGHT_MID, -8, 0);

    //  Left panel — value 
    lv_obj_t *left = make_card(*scr, 8, 48, 148, 140);

    make_label(left, "READING", &lv_font_montserrat_14,
               lv_color_hex(COL_MUTED), LV_ALIGN_TOP_MID, 0, 0);

    *lbl_val = lv_label_create(left);
    lv_label_set_text(*lbl_val, "--");
    lv_obj_set_style_text_font(*lbl_val, &lv_font_montserrat_22, 0);
    lv_obj_set_style_text_color(*lbl_val, accent, 0);
    lv_obj_align(*lbl_val, LV_ALIGN_CENTER, 0, -10);

    *lbl_unit = lv_label_create(left);
    lv_label_set_text(*lbl_unit, unit_str);
    lv_obj_set_style_text_font(*lbl_unit, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(*lbl_unit, lv_color_hex(COL_MUTED), 0);
    lv_obj_align(*lbl_unit, LV_ALIGN_BOTTOM_MID, 0, -20);

    *lbl_status = lv_label_create(left);
    lv_label_set_text(*lbl_status, "---");
    lv_obj_set_style_text_font(*lbl_status, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(*lbl_status, accent, 0);
    lv_obj_align(*lbl_status, LV_ALIGN_BOTTOM_MID, 0, -4);

    //  Right panel — arc gauge 
    lv_obj_t *right = make_card(*scr, 164, 48, 148, 140);
    make_label(right, "INDEX", &lv_font_montserrat_14,
               lv_color_hex(COL_MUTED), LV_ALIGN_TOP_MID, 0, 0);

    *arc = lv_arc_create(right);
    lv_obj_set_size(*arc, 100, 100);
    lv_arc_set_rotation(*arc, 135);
    lv_arc_set_bg_angles(*arc, 0, 270);
    lv_arc_set_value(*arc, 0);
    lv_arc_set_range(*arc, 0, 100);
    lv_obj_set_style_arc_color(*arc, lv_color_hex(COL_SURFACE2), LV_PART_MAIN);
    lv_obj_set_style_arc_color(*arc, accent, LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(*arc, 10, LV_PART_MAIN);
    lv_obj_set_style_arc_width(*arc, 10, LV_PART_INDICATOR);
    lv_obj_remove_style(*arc, nullptr, LV_PART_KNOB);
    lv_obj_clear_flag(*arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(*arc, LV_ALIGN_CENTER, 0, 4);

    //  Bottom — min/max 
    lv_obj_t *stat_row = make_card(*scr, 8, 196, 304, 38);
    lv_obj_set_style_pad_all(stat_row, 6, 0);

    make_label(stat_row, "MIN:", &lv_font_montserrat_14,
               lv_color_hex(COL_MUTED), LV_ALIGN_LEFT_MID, 8, 0);
    *lbl_min = lv_label_create(stat_row);
    lv_label_set_text(*lbl_min, "--");
    lv_obj_set_style_text_font(*lbl_min, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(*lbl_min, lv_color_hex(COL_TEXT), 0);
    lv_obj_align(*lbl_min, LV_ALIGN_LEFT_MID, 44, 0);

    make_label(stat_row, "MAX:", &lv_font_montserrat_14,
               lv_color_hex(COL_MUTED), LV_ALIGN_RIGHT_MID, -70, 0);
    *lbl_max = lv_label_create(stat_row);
    lv_label_set_text(*lbl_max, "--");
    lv_obj_set_style_text_font(*lbl_max, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(*lbl_max, lv_color_hex(COL_TEXT), 0);
    lv_obj_align(*lbl_max, LV_ALIGN_RIGHT_MID, -8, 0);
}

// 
//  Update all live display values
// 
void update_displays() {
    static char buf[32];

    //  Slave 1 (SGP30) 
    uint16_t eco2 = g_eco2;
    StatusInfo si1 = get_status_s1(eco2);

    snprintf(buf, sizeof(buf), "%d", eco2);
    lv_label_set_text(lbl_s1_val, buf);
    lv_obj_set_style_text_color(lbl_s1_val, si1.color, 0);
    lv_label_set_text(lbl_s1_status, si1.text);
    lv_obj_set_style_text_color(lbl_s1_status, si1.color, 0);

    // Arc: map 400-2000 ppm to 0-100
    int arc1_val = constrain(map(eco2, 400, 2000, 0, 100), 0, 100);
    lv_arc_set_value(arc_s1, arc1_val);
    lv_obj_set_style_arc_color(arc_s1, si1.color, LV_PART_INDICATOR);

    // Min/max
    if (eco2 > 0 && eco2 < s1_min) s1_min = eco2;
    if (eco2 > s1_max) s1_max = eco2;
    snprintf(buf, sizeof(buf), "%d", s1_min == 65535 ? 0 : s1_min);
    lv_label_set_text(lbl_s1_min, buf);
    snprintf(buf, sizeof(buf), "%d", s1_max);
    lv_label_set_text(lbl_s1_max, buf);

    //  Slave 2 (PAS CO2) 
    uint16_t co2 = g_co2;
    StatusInfo si2 = get_status_s2(co2);

    if (co2 == 65535) {
        lv_label_set_text(lbl_s2_val, "ERR");
    } else {
        snprintf(buf, sizeof(buf), "%d", co2);
        lv_label_set_text(lbl_s2_val, buf);
    }
    lv_obj_set_style_text_color(lbl_s2_val, si2.color, 0);
    lv_label_set_text(lbl_s2_status, si2.text);
    lv_obj_set_style_text_color(lbl_s2_status, si2.color, 0);

    // Arc: map 400-2000 ppm to 0-100 (ignore error val)
    if (co2 != 65535) {
        int arc2_val = constrain(map(co2, 400, 2000, 0, 100), 0, 100);
        lv_arc_set_value(arc_s2, arc2_val);
        lv_obj_set_style_arc_color(arc_s2, si2.color, LV_PART_INDICATOR);
    }

    // Min/max (exclude error)
    if (co2 != 65535 && co2 > 0 && co2 < s2_min) s2_min = co2;
    if (co2 != 65535 && co2 > s2_max) s2_max = co2;
    snprintf(buf, sizeof(buf), "%d", s2_min == 65535 ? 0 : s2_min);
    lv_label_set_text(lbl_s2_min, buf);
    snprintf(buf, sizeof(buf), "%d", s2_max);
    lv_label_set_text(lbl_s2_max, buf);

    //  Database status 
    bool ts_live  = (g_db_status & 0x01);
    bool aio_live = (g_db_status & 0x02);
    bool mg_live  = (g_db_status & 0x04);

    lv_label_set_text(lbl_ts,    ts_live  ? "LIVE" : "OFFLINE");
    lv_label_set_text(lbl_aio,   aio_live ? "LIVE" : "OFFLINE");
    lv_label_set_text(lbl_mongo, mg_live  ? "LIVE" : "OFFLINE");

    lv_obj_set_style_text_color(lbl_ts,    ts_live  ? lv_color_hex(COL_OK) : lv_color_hex(COL_ERROR), 0);
    lv_obj_set_style_text_color(lbl_aio,   aio_live ? lv_color_hex(COL_OK) : lv_color_hex(COL_ERROR), 0);
    lv_obj_set_style_text_color(lbl_mongo, mg_live  ? lv_color_hex(COL_OK) : lv_color_hex(COL_ERROR), 0);

    // Last update
    uint32_t age = (millis() - last_data_ms) / 1000;
    snprintf(buf, sizeof(buf), "Updated %lus ago", age);
    lv_label_set_text(lbl_last_update, buf);
}

// 
//  I2C Slave — read incoming packet from Pi
// 
void i2c_slave_task() {
    uint8_t packet[PACKET_SIZE];
    int len = i2c_slave_read_buffer(I2C_PORT, packet, PACKET_SIZE, pdMS_TO_TICKS(5));
    if (len == PACKET_SIZE) {
        // Verify checksum
        uint8_t chk = packet[0] ^ packet[1] ^ packet[2] ^ packet[3] ^ packet[4];
        if (chk == packet[5]) {
            g_eco2      = ((uint16_t)packet[0] << 8) | packet[1];
            g_co2       = ((uint16_t)packet[2] << 8) | packet[3];
            g_db_status = packet[4];
            last_data_ms = millis();
            g_data_ready = true;
            Serial.printf("[I2C] eco2=%d co2=%d db=0x%02X\n",
                          g_eco2, g_co2, g_db_status);
        } else {
            Serial.println("[I2C] Checksum mismatch — packet discarded");
        }
    }
}

// 
//  setup()
// 
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("[CYD] Booting Slave 3...");

    //  TFT init 
    tft.init();
    tft.setRotation(1);   // landscape
    tft.fillScreen(TFT_BLACK);

    //  Touch init 
    SPI.begin();
    touch.begin();
    touch.setRotation(1);

    //  I2C slave init 
    i2c_config_t conf = {};
    conf.mode                = I2C_MODE_SLAVE;
    conf.sda_io_num          = (gpio_num_t)I2C_SDA;
    conf.scl_io_num          = (gpio_num_t)I2C_SCL;
    conf.sda_pullup_en       = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en       = GPIO_PULLUP_ENABLE;
    conf.slave.addr_10bit_en = 0;
    conf.slave.slave_addr    = SLAVE_ADDR;

    esp_err_t err;
    err = i2c_param_config(I2C_PORT, &conf);
    Serial.printf("[I2C] param_config: %s\n", esp_err_to_name(err));
    err = i2c_driver_install(I2C_PORT, I2C_MODE_SLAVE, I2C_BUF_SIZE, I2C_BUF_SIZE, 0);
    Serial.printf("[I2C] driver_install: %s\n", esp_err_to_name(err));
    Serial.printf("[CYD] I2C slave ready at 0x%02X | SDA=GPIO%d SCL=GPIO%d\n",
                  SLAVE_ADDR, I2C_SDA, I2C_SCL);

    //  LVGL init 
    lv_init();
    lv_tick_set_cb(lv_tick_cb);

    disp = lv_display_create(SCREEN_WIDTH, SCREEN_HEIGHT);
    lv_display_set_flush_cb(disp, disp_flush);
    lv_display_set_buffers(disp, draw_buf, nullptr,
                           sizeof(draw_buf), LV_DISPLAY_RENDER_MODE_PARTIAL);

    indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_read);

    //  Build all screens 
    build_home_screen();
    build_sensor_screen(&scr_s1, "SLAVE 1", "SGP30",
                        "ppm eCO\xE2\x82\x82",
                        lv_color_hex(COL_TEAL),
                        &lbl_s1_val, &lbl_s1_unit, &lbl_s1_status,
                        &lbl_s1_min, &lbl_s1_max, &arc_s1);
    build_sensor_screen(&scr_s2, "SLAVE 2", "PAS CO\xE2\x82\x82",
                        "ppm CO\xE2\x82\x82",
                        lv_color_hex(COL_VIOLET),
                        &lbl_s2_val, &lbl_s2_unit, &lbl_s2_status,
                        &lbl_s2_min, &lbl_s2_max, &arc_s2);

    // Load home screen
    lv_scr_load(scr_home);
    Serial.println("[CYD] LVGL screens built — ready");
}

// 
//  loop()
// 
void loop() {
    lv_timer_handler();   // LVGL processing — must be called regularly
    i2c_slave_task();     // Check for incoming I2C data

    if (g_data_ready) {
        update_displays();
        g_data_ready = false;
    }

    delay(5);   // ~200Hz loop — sufficient for 30fps LVGL rendering
}

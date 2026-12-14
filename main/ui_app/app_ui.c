#include "app_ui.h"

#include <math.h>

#include "app_buzzer.h"
#include "app_events.h"
#include "app_state.h"
#include "app_usb_pd.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "reflow/reflow_service.h"
#include "ui.h"

#define TAG "app_ui"

// chart
lv_chart_series_t *ui_Chart1_series_1 = NULL;
lv_chart_series_t *ui_Chart1_series_2 = NULL;
lv_chart_series_t *ui_ReflowRunChart_series_tset = NULL;
lv_chart_series_t *ui_ReflowRunChart_series_temp = NULL;

// 在文件开头添加宏定义
#define SLIDER_SCROLL_MIN_INTERVAL 10   // min time interval between scrolls (ms)
#define SLIDER_SCROLL_MAX_INTERVAL 200  // max time interval between scrolls (ms)
#define SLIDER_SCROLL_MIN_STEP_SIZE 1
#define SLIDER_SCROLL_MAX_STEP_SIZE 10

// 定义一个结构体来管理 slider 的快速滚动状态
typedef struct {
    uint32_t last_tick;
    int16_t last_value;
    bool is_init;  // 添加初始化标志
} slider_scroll_state_t;

// 为每个需要快速滚动的 slider 创建状态变量
static slider_scroll_state_t temp_slider_state;
static slider_scroll_state_t power_slider_state;
static slider_scroll_state_t bl_slider_state;
static slider_scroll_state_t vol_slider_state;

static lv_group_t *s_ui_group = NULL;

typedef enum {
    REFLOW_UI_MODE_NONE = 0,
    REFLOW_UI_MODE_SELECT,
    REFLOW_UI_MODE_EDIT,
} reflow_ui_mode_t;

typedef enum {
    REFLOW_EDIT_FIELD_TEMP = 0,
    REFLOW_EDIT_FIELD_TIME,
} reflow_edit_field_t;

static reflow_ui_mode_t s_reflow_ui_mode = REFLOW_UI_MODE_NONE;
static uint8_t s_reflow_select_profile_id = 0;
static uint8_t s_reflow_edit_profile_id = 0;
static uint8_t s_reflow_edit_point_idx = 0;
static reflow_point_t s_reflow_edit_work[8];
static reflow_edit_field_t s_reflow_edit_field = REFLOW_EDIT_FIELD_TEMP;
static bool s_reflow_edit_ignore_click_once = false;
static bool s_reflow_start_ignore_click_once = false;

// 记忆温度预设页（M1 / M2 / M3）
static lv_obj_t *s_preset_page = NULL;
static lv_obj_t *s_preset_label_temp = NULL;
static lv_obj_t *s_preset_label_power = NULL;
static lv_obj_t *s_preset_label_status = NULL;
static lv_obj_t *s_preset_btns[APP_TEMP_PRESET_COUNT] = {NULL};
static lv_obj_t *s_preset_btn_val_labels[APP_TEMP_PRESET_COUNT] = {NULL};
static int8_t s_preset_edit_idx = -1;
static uint16_t s_preset_edit_temp = 100;
static slider_scroll_state_t s_preset_scroll_state = {0};

static void reflow_edit_update_hint(void);

// 获取滚动步长的函数
static int slider_scroll_speed_get_step(slider_scroll_state_t *state) {
    uint32_t interval = lv_tick_elaps(state->last_tick);
    state->last_tick = lv_tick_get();

    if (interval <= SLIDER_SCROLL_MIN_INTERVAL) {
        return SLIDER_SCROLL_MAX_STEP_SIZE;
    } else if (interval >= SLIDER_SCROLL_MAX_INTERVAL) {
        return SLIDER_SCROLL_MIN_STEP_SIZE;
    }

    float factor = (float)(interval - SLIDER_SCROLL_MIN_INTERVAL) / (SLIDER_SCROLL_MAX_INTERVAL - SLIDER_SCROLL_MIN_INTERVAL);
    int step = (int)((1.0 - factor) * (SLIDER_SCROLL_MAX_STEP_SIZE - SLIDER_SCROLL_MIN_STEP_SIZE));

    return step > 0 ? step : 1;
}

// 通用的slider快速滚动处理函数
static int handle_slider_fast_scroll(slider_scroll_state_t *state, lv_obj_t *slider, int current_value) {
    // 第一次使用时初始化last_value
    if (!state->is_init) {
        state->last_value = current_value;
        state->is_init = true;
        return current_value;
    }

    int step = slider_scroll_speed_get_step(state);
    int diff = current_value - state->last_value;

    if (diff != 0) {
        if (diff > 0) {
            current_value = state->last_value + step;
        } else {
            current_value = state->last_value - step;
        }

        // 确保值在有效范围内
        if (current_value < lv_slider_get_min_value(slider)) {
            current_value = lv_slider_get_min_value(slider);
        }
        if (current_value > lv_slider_get_max_value(slider)) {
            current_value = lv_slider_get_max_value(slider);
        }
        lv_obj_set_style_anim_time(slider, 50, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_slider_set_value(slider, current_value, LV_ANIM_ON);
        state->last_value = current_value;
    }

    return current_value;
}

static void button_heating_toggle_event_cb(lv_event_t *e) {
    lv_obj_t *btn = lv_event_get_target(e);

    // 电压小于 min_voltage 禁止开启加热
    app_state_t st = {0};
    app_state_snapshot(&st);
    if (st.power.voltage < st.power.min_voltage) {
        app_event_t ev = {.type = APP_EVENT_SET_HEATING};
        ev.value.b = false;
        (void)app_events_post(&ev, 0);

        bsp_display_lock(0);
        lv_obj_clear_state(btn, LV_STATE_CHECKED);
        lv_obj_set_style_text_decor(ui_LabelHeatingToggle, LV_TEXT_DECOR_STRIKETHROUGH, LV_PART_MAIN | LV_STATE_DEFAULT);
        bsp_display_unlock();

        // 发出警报
        beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.2, 0.01, 2);
        return;
    }

    bool heating_on = lv_obj_has_state(btn, LV_STATE_CHECKED);
    app_event_t ev = {.type = APP_EVENT_SET_HEATING};
    ev.value.b = heating_on;
    (void)app_events_post(&ev, 0);

    bsp_display_lock(0);
    lv_label_set_text(ui_LabelHeatingToggle, heating_on ? "STOP" : "START");
    lv_obj_set_style_text_decor(ui_LabelHeatingToggle, LV_TEXT_DECOR_NONE, LV_PART_MAIN | LV_STATE_DEFAULT);
    bsp_display_unlock();
}

static void slider_set_temp_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_VALUE_CHANGED) {
        int current_value = lv_slider_get_value(slider);
        current_value = handle_slider_fast_scroll(&temp_slider_state, slider, current_value);

        // 更新状态和显示
        app_event_t ev = {.type = APP_EVENT_SET_PID_TARGET};
        ev.value.u16 = (uint16_t)current_value;
        (void)app_events_post(&ev, 0);

        char buf_set_temp[16];
        snprintf(buf_set_temp, sizeof(buf_set_temp), "%d℃", current_value);
        bsp_display_lock(0);
        lv_label_set_text(ui_LabelSetTemp, buf_set_temp);

        // test ui
        char buf0[16];
        snprintf(buf0, sizeof(buf0), "%d℃", current_value);
        lv_label_set_text(ui_LabelRealTemp3, buf0);

        bsp_display_unlock();
    }
}

static void slider_set_max_power_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_VALUE_CHANGED) {
        int current_value = lv_slider_get_value(slider);
        current_value = handle_slider_fast_scroll(&power_slider_state, slider, current_value);

        // 更新状态和显示
        app_event_t ev = {.type = APP_EVENT_SET_SUPPLY_MAX_POWER};
        ev.value.u8 = (uint8_t)current_value;
        (void)app_events_post(&ev, 0);

        char buf_set_max_power[16];
        snprintf(buf_set_max_power, sizeof(buf_set_max_power), "%dW", current_value);
        bsp_display_lock(0);
        lv_label_set_text(ui_LabelSetMaxPower, buf_set_max_power);
        bsp_display_unlock();
    }
}

static void slider_set_rpcb_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_PCB_R_AT_20C};
    ev.value.u16 = (uint16_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_pcb_r[16];
    snprintf(buf_set_pcb_r, sizeof(buf_set_pcb_r), "%.2fR", (float)current_value / 100.0f);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetRPcb, buf_set_pcb_r);
    bsp_display_unlock();
}

static void slider_set_rdiv_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_UPPER_DIV_R};
    ev.value.u16 = (uint16_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_rdiv[16];
    snprintf(buf_set_rdiv, sizeof(buf_set_rdiv), "%dR", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetRDiv, buf_set_rdiv);
    bsp_display_unlock();
}

static void slider_set_adc_offset_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_ADC_OFFSET};
    ev.value.i16 = (int16_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_adcoffset[16];
    snprintf(buf_set_adcoffset, sizeof(buf_set_adcoffset), "%+dmV", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetADCOffset, buf_set_adcoffset);
    bsp_display_unlock();
}

static void slider_set_bl_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_VALUE_CHANGED) {
        int current_value = lv_slider_get_value(slider);
        current_value = handle_slider_fast_scroll(&bl_slider_state, slider, current_value);

        // 更新状态和显示
        app_event_t ev = {.type = APP_EVENT_SET_BRIGHTNESS};
        ev.value.u8 = (uint8_t)current_value;
        (void)app_events_post(&ev, 0);

        char buf_set_bl[16];
        snprintf(buf_set_bl, sizeof(buf_set_bl), "%d%%", current_value);
        bsp_display_lock(0);
        lv_label_set_text(ui_LabelSetBL, buf_set_bl);
        bsp_display_unlock();
    }
}

static void slider_set_vol_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_VALUE_CHANGED) {
        int current_value = lv_slider_get_value(slider);
        current_value = handle_slider_fast_scroll(&vol_slider_state, slider, current_value);

        // 更新状态和显示
        app_event_t ev = {.type = APP_EVENT_SET_BUZZER_VOLUME};
        ev.value.u8 = (uint8_t)current_value;
        (void)app_events_post(&ev, 0);

        char buf_set_vol[16];
        snprintf(buf_set_vol, sizeof(buf_set_vol), "%d%%", current_value);
        bsp_display_lock(0);
        lv_label_set_text(ui_LabelSetVol, buf_set_vol);
        bsp_display_unlock();
    }
}

static void slider_set_note_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_BUZZER_NOTE};
    ev.value.u8 = (uint8_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_note[16];
    snprintf(buf_set_note, sizeof(buf_set_note), "%d", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetNote, buf_set_note);
    bsp_display_unlock();
}

static void slider_set_kp_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    uint16_t value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_PID_KP};
    ev.value.f = (float)value;
    (void)app_events_post(&ev, 0);

    char buf_set_kp[16];
    snprintf(buf_set_kp, sizeof(buf_set_kp), "%d", value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetKp, buf_set_kp);
    bsp_display_unlock();
}

static void slider_set_ki_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    uint16_t value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_PID_KI};
    // UI slider is integer-only. Map to a small Ki range suitable for positional PID.
    // With PID_LOOP_PERIOD_MS=100ms and pid_ctrl's integral not scaled by dt, Ki must be small.
    ev.value.f = (float)value / 1000.0f; // 1 slider step = 0.001
    (void)app_events_post(&ev, 0);

    char buf_set_ki[16];
    snprintf(buf_set_ki, sizeof(buf_set_ki), "%.3f", (double)ev.value.f);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetKi, buf_set_ki);
    bsp_display_unlock();
}

static void slider_set_kd_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    uint16_t value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_PID_KD};
    ev.value.f = (float)value;
    (void)app_events_post(&ev, 0);

    char buf_set_kd[16];
    snprintf(buf_set_kd, sizeof(buf_set_kd), "%d", value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetKd, buf_set_kd);
    bsp_display_unlock();
}

static void chart_draw_event_cb(lv_event_t *e) {
    lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);
    if (!lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_TICK_LABEL))
        return;
    if (dsc->text == NULL)
        return;

    if (dsc->id == LV_CHART_AXIS_PRIMARY_X) {
        const char *px[] = {"0", "", "20", "", "40", "", "60", "", "80", "", "100", "", "120"};
        lv_snprintf(dsc->text, dsc->text_length, "%s", px[dsc->value]);
    }
    if (dsc->id == LV_CHART_AXIS_SECONDARY_Y) {
        lv_snprintf(dsc->text, dsc->text_length, "%d", dsc->value / 100);
    }
}

static void chart_clicked_event_cb(lv_event_t *e) {
    app_event_t ev = {.type = APP_EVENT_DATA_RECORD_RESTART};
    (void)app_events_post(&ev, 0);
}

// REFLOW chart: faded area under the real-temp series + custom divider line styling.
// This is based on LVGL's lv_example_chart_5 idea (draw masks + custom division lines).
#if defined(LV_DRAW_COMPLEX) && LV_DRAW_COMPLEX
static int16_t s_reflow_line_mask_id = LV_MASK_ID_INV;
static int16_t s_reflow_fade_mask_id = LV_MASK_ID_INV;
static lv_draw_mask_line_param_t s_reflow_line_mask_param;
static lv_draw_mask_fade_param_t s_reflow_fade_mask_param;
#endif

static void reflow_chart_draw_event_cb(lv_event_t *e) {
    lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);
    if (dsc == NULL) return;

    lv_obj_t *chart = lv_event_get_target(e);
    const lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_DRAW_PART_BEGIN) {
        if (lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_DIV_LINE_HOR) ||
            lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_DIV_LINE_VER)) {
            if (dsc->line_dsc) {
                dsc->line_dsc->color = lv_color_hex(0x222222);
                dsc->line_dsc->width = 1;
#if defined(LV_DRAW_COMPLEX) && LV_DRAW_COMPLEX
                dsc->line_dsc->dash_width = 4;
                dsc->line_dsc->dash_gap = 4;
#endif
            }
            return;
        }

        if (!lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_LINE_AND_POINT)) return;
        if (dsc->p1 == NULL || dsc->p2 == NULL || dsc->line_dsc == NULL || dsc->draw_ctx == NULL) return;

        // Only fill under the real-temp series.
        if (dsc->sub_part_ptr != (void *)ui_ReflowRunChart_series_temp) return;

#if defined(LV_DRAW_COMPLEX) && LV_DRAW_COMPLEX
        lv_area_t content;
        lv_obj_get_content_coords(chart, &content);

        lv_area_t a;
        a.x1 = LV_MIN(dsc->p1->x, dsc->p2->x) - 1;
        a.x2 = LV_MAX(dsc->p1->x, dsc->p2->x) + 1;
        a.y1 = LV_MIN(dsc->p1->y, dsc->p2->y);
        a.y2 = content.y2;

        // Clip to the area under the current line segment.
        // LVGL v8 API uses *_points_init here (see lv_example_chart_5).
        lv_draw_mask_line_points_init(&s_reflow_line_mask_param,
                                      dsc->p1->x, dsc->p1->y,
                                      dsc->p2->x, dsc->p2->y,
                                      LV_DRAW_MASK_LINE_SIDE_BOTTOM);
        s_reflow_line_mask_id = lv_draw_mask_add(&s_reflow_line_mask_param, NULL);

        // Add a vertical fade so the fill dissipates towards the x-axis.
        lv_draw_mask_fade_init(&s_reflow_fade_mask_param, &a, LV_OPA_40, a.y1, LV_OPA_TRANSP, a.y2);
        s_reflow_fade_mask_id = lv_draw_mask_add(&s_reflow_fade_mask_param, NULL);

        lv_draw_rect_dsc_t rect;
        lv_draw_rect_dsc_init(&rect);
        rect.bg_color = dsc->line_dsc->color;
        rect.bg_opa = LV_OPA_40;
        rect.border_width = 0;
        lv_draw_rect(dsc->draw_ctx, &rect, &a);
#endif
        return;
    }

    if (code == LV_EVENT_DRAW_PART_END) {
#if defined(LV_DRAW_COMPLEX) && LV_DRAW_COMPLEX
        if (!lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_LINE_AND_POINT)) return;
        if (s_reflow_line_mask_id != LV_MASK_ID_INV) {
            lv_draw_mask_remove_id(s_reflow_line_mask_id);
            lv_draw_mask_free_param(&s_reflow_line_mask_param);
            s_reflow_line_mask_id = LV_MASK_ID_INV;
        }
        if (s_reflow_fade_mask_id != LV_MASK_ID_INV) {
            lv_draw_mask_remove_id(s_reflow_fade_mask_id);
            lv_draw_mask_free_param(&s_reflow_fade_mask_param);
            s_reflow_fade_mask_id = LV_MASK_ID_INV;
        }
#endif
        return;
    }
}

static void slider_set_tilt_threshold_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_TILT_THRESHOLD};
    ev.value.u8 = (uint8_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_tilt[16];
    snprintf(buf_set_tilt, sizeof(buf_set_tilt), "%d°", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetTiltThreshold, buf_set_tilt);
    bsp_display_unlock();
}

static void slider_set_shunt_r_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_SHUNT_RES};
    ev.value.u8 = (uint8_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_shunt_r[16];
    snprintf(buf_set_shunt_r, sizeof(buf_set_shunt_r), "%dmR", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetShuntR, buf_set_shunt_r);
    bsp_display_unlock();
}

static void slider_set_min_volt_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    app_event_t ev = {.type = APP_EVENT_SET_MIN_VOLTAGE};
    ev.value.u8 = (uint8_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf_set_min_volt[16];
    snprintf(buf_set_min_volt, sizeof(buf_set_min_volt), "%dV", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetMinVolt, buf_set_min_volt);
    bsp_display_unlock();
}

static void slider_set_soft_start_time_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    int current_value = lv_slider_get_value(slider);
    if (current_value < 0) current_value = 0;
    if (current_value > 10) current_value = 10;

    app_event_t ev = {.type = APP_EVENT_SET_SOFT_START_TIME};
    ev.value.u8 = (uint8_t)current_value;
    (void)app_events_post(&ev, 0);

    char buf[16];
    snprintf(buf, sizeof(buf), "%ds", current_value);
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelSetSoftStartTime, buf);
    bsp_display_unlock();
}

static void reflow_hint_set(const char *text) {
    const bool visible = (text != NULL && text[0] != '\0');
    bsp_display_lock(0);
    lv_label_set_text(ui_LabelReflowRunHint, visible ? text : "");
    if (visible) {
        lv_obj_clear_flag(ui_LabelReflowRunHint, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(ui_LabelReflowRunHint, LV_OBJ_FLAG_HIDDEN);
    }
    bsp_display_unlock();
}

static void reflow_ui_exit_mode(void) {
    s_reflow_ui_mode = REFLOW_UI_MODE_NONE;
    s_reflow_edit_field = REFLOW_EDIT_FIELD_TEMP;
    lv_group_set_editing(s_ui_group, false);
    lv_obj_add_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);
    reflow_hint_set("");
}

static void reflow_select_mode_toggle(void) {
    reflow_snapshot_t snap = {0};
    reflow_service_snapshot(&snap);
    if (snap.state == REFLOW_STATE_RUNNING || snap.state == REFLOW_STATE_PAUSED) return;

    if (s_reflow_ui_mode == REFLOW_UI_MODE_SELECT) {
        reflow_ui_exit_mode();
        return;
    }
    s_reflow_ui_mode = REFLOW_UI_MODE_SELECT;
    s_reflow_select_profile_id = snap.profile_id;
    lv_group_set_editing(s_ui_group, true);
    lv_obj_clear_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);

    char buf[32];
    snprintf(buf, sizeof(buf), "SEL REFLOW%u", (unsigned)(s_reflow_select_profile_id + 1));
    reflow_hint_set(buf);
}

static void reflow_edit_enter(void) {
    reflow_snapshot_t snap = {0};
    reflow_service_snapshot(&snap);
    if (snap.state == REFLOW_STATE_RUNNING || snap.state == REFLOW_STATE_PAUSED) return;

    const uint8_t profile_id = snap.profile_id;
    if (!reflow_service_get_profile_points(profile_id, s_reflow_edit_work, 8)) return;

    s_reflow_ui_mode = REFLOW_UI_MODE_EDIT;
    s_reflow_edit_profile_id = profile_id;
    s_reflow_edit_point_idx = 0;
    s_reflow_edit_field = REFLOW_EDIT_FIELD_TEMP;  // start from P0 TEMP
    lv_group_set_editing(s_ui_group, true);
    lv_obj_clear_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);

    reflow_edit_update_hint();
}

static bool reflow_edit_is_done(void) {
    return (s_reflow_edit_point_idx == 7 && s_reflow_edit_field == REFLOW_EDIT_FIELD_TEMP);
}

static void reflow_edit_advance_step(void) {
    if (s_reflow_ui_mode != REFLOW_UI_MODE_EDIT) return;

    if (reflow_edit_is_done()) {
        // Completed all fields -> exit editing and move focus to START/STOP.
        reflow_ui_exit_mode();
        if (s_ui_group) lv_group_focus_obj(ui_ButtonReflowRunStart);
        return;
    }

    // Sequence:
    // P0: TEMP -> P1: TIME -> TEMP -> P2: TIME -> TEMP ... -> P7: TIME -> TEMP -> exit
    if (s_reflow_edit_point_idx == 0 && s_reflow_edit_field == REFLOW_EDIT_FIELD_TEMP) {
        s_reflow_edit_point_idx = 1;
        s_reflow_edit_field = REFLOW_EDIT_FIELD_TIME;
        return;
    }

    if (s_reflow_edit_field == REFLOW_EDIT_FIELD_TIME) {
        s_reflow_edit_field = REFLOW_EDIT_FIELD_TEMP;
        return;
    }

    // TEMP -> next point TIME (except done handled above)
    s_reflow_edit_point_idx++;
    s_reflow_edit_field = REFLOW_EDIT_FIELD_TIME;
}

static void reflow_edit_update_hint(void) {
    if (s_reflow_ui_mode != REFLOW_UI_MODE_EDIT) return;

    char buf[48];
    const reflow_point_t p = s_reflow_edit_work[s_reflow_edit_point_idx];
    if (s_reflow_edit_field == REFLOW_EDIT_FIELD_TIME) {
        snprintf(buf, sizeof(buf), "P%u t:%us", (unsigned)s_reflow_edit_point_idx, (unsigned)p.t_s);
    } else {
        snprintf(buf, sizeof(buf), "P%u T:%d℃", (unsigned)s_reflow_edit_point_idx, (int)p.temp_c);
    }
    reflow_hint_set(buf);
}

static void reflow_edit_apply_delta(int delta) {
    if (s_reflow_ui_mode != REFLOW_UI_MODE_EDIT) return;
    if (delta == 0) return;

    const uint8_t i = s_reflow_edit_point_idx;
    reflow_point_t p = s_reflow_edit_work[i];

    if (s_reflow_edit_field == REFLOW_EDIT_FIELD_TIME) {
        if (i == 0) {
            // Keep P0 at t=0.
            reflow_edit_update_hint();
            return;
        }

        // Editing TIME shifts this point and all subsequent points together (preserves relative segments).
        const uint16_t prev = s_reflow_edit_work[i - 1].t_s;
        const uint16_t last = s_reflow_edit_work[7].t_s;

        const int min_t = (int)prev + 1;
        const int max_t = (int)p.t_s + (600 - (int)last);

        int new_t = (int)p.t_s + delta;
        if (new_t < min_t) new_t = min_t;
        if (new_t > max_t) new_t = max_t;

        const int applied = new_t - (int)p.t_s;
        if (applied != 0) {
            for (uint8_t j = i; j < 8; j++) s_reflow_edit_work[j].t_s = (uint16_t)((int)s_reflow_edit_work[j].t_s + applied);
        }
    } else {
        int v = (int)p.temp_c + delta;
        if (v < 20) v = 20;
        if (v > 260) v = 260;
        s_reflow_edit_work[i].temp_c = (int16_t)v;
    }

    // Apply to service (RAM only). UI will redraw when profile_revision bumps.
    (void)reflow_service_replace_profile_points(s_reflow_edit_profile_id, s_reflow_edit_work, 8);
    reflow_edit_update_hint();
}

static void button_reflow_select_event_cb(lv_event_t *e) {
    const lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_CLICKED) {
        if (s_reflow_ui_mode == REFLOW_UI_MODE_EDIT) return;
        reflow_select_mode_toggle();
    } else if (code == LV_EVENT_KEY) {
        if (s_reflow_ui_mode != REFLOW_UI_MODE_SELECT) return;

        const uint32_t key = lv_event_get_key(e);
        const int delta = (key == LV_KEY_RIGHT) ? 1 : ((key == LV_KEY_LEFT) ? -1 : 0);
        if (delta == 0) return;

        int next = (int)s_reflow_select_profile_id + delta;
        if (next < 0) next = 2;
        if (next > 2) next = 0;
        s_reflow_select_profile_id = (uint8_t)next;

        app_event_t ev = {.type = APP_EVENT_REFLOW_SET_PROFILE};
        ev.value.u8 = s_reflow_select_profile_id;
        (void)app_events_post(&ev, 0);

        char buf[32];
        snprintf(buf, sizeof(buf), "SEL REFLOW%u", (unsigned)(s_reflow_select_profile_id + 1));
        reflow_hint_set(buf);
    }
}

static void button_reflow_edit_event_cb(lv_event_t *e) {
    const lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_CLICKED) {
        if (s_reflow_edit_ignore_click_once) {
            s_reflow_edit_ignore_click_once = false;
            return;
        }
        if (s_reflow_ui_mode == REFLOW_UI_MODE_SELECT) return;

        if (s_reflow_ui_mode != REFLOW_UI_MODE_EDIT) {
            reflow_edit_enter();
            return;
        }

        reflow_edit_advance_step();
        reflow_edit_update_hint();
        return;
    }

    if (code == LV_EVENT_KEY) {
        if (s_reflow_ui_mode != REFLOW_UI_MODE_EDIT) return;
        const uint32_t key = lv_event_get_key(e);
        const int delta = (key == LV_KEY_RIGHT) ? 1 : ((key == LV_KEY_LEFT) ? -1 : 0);
        reflow_edit_apply_delta(delta);
        return;
    }

    if (code == LV_EVENT_LONG_PRESSED) {
        if (s_reflow_ui_mode != REFLOW_UI_MODE_EDIT) return;
        s_reflow_edit_ignore_click_once = true;
        reflow_ui_exit_mode();
        if (s_ui_group) lv_group_focus_obj(ui_ButtonReflowRunEdit);
        return;
    }
}

static void button_reflow_start_event_cb(lv_event_t *e) {
    if (s_reflow_ui_mode != REFLOW_UI_MODE_NONE) return;  // avoid accidental run while selecting/editing

    reflow_snapshot_t snap = {0};
    reflow_service_snapshot(&snap);

    const lv_event_code_t code = lv_event_get_code(e);
    app_event_t ev = {0};

    if (code == LV_EVENT_CLICKED) {
        if (s_reflow_start_ignore_click_once) {
            s_reflow_start_ignore_click_once = false;
            return;
        }
        ev.type = (snap.state == REFLOW_STATE_RUNNING) ? APP_EVENT_REFLOW_PAUSE : APP_EVENT_REFLOW_START;
        (void)app_events_post(&ev, 0);
        return;
    }

    if (code == LV_EVENT_LONG_PRESSED) {
        if (snap.state == REFLOW_STATE_RUNNING || snap.state == REFLOW_STATE_PAUSED) {
            s_reflow_start_ignore_click_once = true;
            ev.type = APP_EVENT_REFLOW_STOP;
            (void)app_events_post(&ev, 0);
        }
    }
}

static void preset_update_button_visuals(uint16_t target_temp, bool heating_on, const uint16_t *presets) {
    for (int i = 0; i < APP_TEMP_PRESET_COUNT; i++) {
        if (s_preset_btns[i] == NULL || s_preset_btn_val_labels[i] == NULL) continue;

        const bool is_editing_this = (s_preset_edit_idx == i);
        const uint16_t show_temp = is_editing_this ? s_preset_edit_temp : (presets ? presets[i] : 0);

        char buf[16];
        snprintf(buf, sizeof(buf), "%u℃", (unsigned)show_temp);
        lv_label_set_text(s_preset_btn_val_labels[i], buf);

        if (is_editing_this) {
            lv_obj_set_style_bg_color(s_preset_btns[i], lv_color_hex(0x4A3510), LV_PART_MAIN | LV_STATE_DEFAULT);
            lv_obj_set_style_border_color(s_preset_btns[i], lv_color_hex(0xF5A623), LV_PART_MAIN | LV_STATE_FOCUSED);
            lv_obj_set_style_border_width(s_preset_btns[i], 2, LV_PART_MAIN | LV_STATE_FOCUSED);
            lv_obj_set_style_border_color(s_preset_btns[i], lv_color_hex(0xF5A623), LV_PART_MAIN | LV_STATE_EDITED);
            lv_obj_set_style_border_width(s_preset_btns[i], 2, LV_PART_MAIN | LV_STATE_EDITED);
        } else if (heating_on && presets != NULL && target_temp == presets[i]) {
            lv_obj_set_style_bg_color(s_preset_btns[i], lv_color_hex(0x145A4F), LV_PART_MAIN | LV_STATE_DEFAULT);
            lv_obj_set_style_border_color(s_preset_btns[i], lv_color_hex(0x1AD1B2), LV_PART_MAIN | LV_STATE_FOCUSED);
            lv_obj_set_style_border_width(s_preset_btns[i], 2, LV_PART_MAIN | LV_STATE_FOCUSED);
        } else {
            lv_obj_set_style_bg_color(s_preset_btns[i], lv_color_hex(0x252525), LV_PART_MAIN | LV_STATE_DEFAULT);
            lv_obj_set_style_border_color(s_preset_btns[i], lv_color_hex(0x5299B3), LV_PART_MAIN | LV_STATE_FOCUSED);
            lv_obj_set_style_border_width(s_preset_btns[i], 2, LV_PART_MAIN | LV_STATE_FOCUSED);
        }
    }
}

static void preset_exit_edit_mode(void) {
    s_preset_edit_idx = -1;
    if (s_ui_group) lv_group_set_editing(s_ui_group, false);
    lv_obj_add_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);
}

static void preset_apply_slot_and_heat(uint8_t idx) {
    if (idx >= APP_TEMP_PRESET_COUNT) return;

    app_state_t st = {0};
    app_state_snapshot(&st);
    const uint16_t target_temp = st.temp.presets[idx];

    // 若当前正在以该槽位温度加热，再次短按直接停止加热
    if (st.heating.on && st.temp.pid_target == target_temp) {
        app_event_t ev_heat = {.type = APP_EVENT_SET_HEATING};
        ev_heat.value.b = false;
        (void)app_events_post(&ev_heat, 0);

        lv_obj_clear_state(ui_ButtonHeatingToggle, LV_STATE_CHECKED);
        lv_obj_clear_state(ui_ContainerPageM2, LV_STATE_CHECKED);
        lv_label_set_text(ui_LabelHeatingToggle, "START");
        lv_obj_set_style_text_decor(ui_LabelHeatingToggle, LV_TEXT_DECOR_NONE, LV_PART_MAIN | LV_STATE_DEFAULT);

        preset_update_button_visuals(target_temp, false, st.temp.presets);
        beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.05, 0.01, 1);
        return;
    }

    // 1. 切换恒温目标温度
    app_event_t ev_temp = {.type = APP_EVENT_SET_PID_TARGET};
    ev_temp.value.u16 = target_temp;
    (void)app_events_post(&ev_temp, 0);

    char buf_temp[16];
    snprintf(buf_temp, sizeof(buf_temp), "%u℃", (unsigned)target_temp);
    lv_label_set_text(ui_LabelSetTemp, buf_temp);
    lv_label_set_text(ui_LabelRealTemp3, buf_temp);
    lv_slider_set_value(ui_SliderSetTemp, (int32_t)target_temp, LV_ANIM_OFF);
    temp_slider_state.last_value = (int16_t)target_temp;
    temp_slider_state.is_init = true;

    // 2. 欠压检查与自动开启加热
    if (st.power.voltage < (float)st.power.min_voltage) {
        app_event_t ev_heat = {.type = APP_EVENT_SET_HEATING};
        ev_heat.value.b = false;
        (void)app_events_post(&ev_heat, 0);

        lv_obj_clear_state(ui_ButtonHeatingToggle, LV_STATE_CHECKED);
        lv_obj_clear_state(ui_ContainerPageM2, LV_STATE_CHECKED);
        lv_label_set_text(ui_LabelHeatingToggle, "START");
        lv_obj_set_style_text_decor(ui_LabelHeatingToggle, LV_TEXT_DECOR_STRIKETHROUGH, LV_PART_MAIN | LV_STATE_DEFAULT);

        beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.2, 0.01, 2);
        return;
    }

    app_event_t ev_heat = {.type = APP_EVENT_SET_HEATING};
    ev_heat.value.b = true;
    (void)app_events_post(&ev_heat, 0);

    lv_obj_add_state(ui_ButtonHeatingToggle, LV_STATE_CHECKED);
    lv_obj_add_state(ui_ContainerPageM2, LV_STATE_CHECKED);
    lv_label_set_text(ui_LabelHeatingToggle, "STOP");
    lv_obj_set_style_text_decor(ui_LabelHeatingToggle, LV_TEXT_DECOR_NONE, LV_PART_MAIN | LV_STATE_DEFAULT);

    beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.05, 0.01, 1);
}

static void preset_btn_event_cb(lv_event_t *e) {
    const lv_event_code_t code = lv_event_get_code(e);
    const uint8_t idx = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    if (idx >= APP_TEMP_PRESET_COUNT) return;

    if (code == LV_EVENT_FOCUSED) {
        if (s_preset_page) {
            lv_obj_scroll_to_view(s_preset_page, LV_ANIM_ON);
        }
        return;
    }

    if (code == LV_EVENT_LONG_PRESSED) {
        app_state_t st = {0};
        app_state_snapshot(&st);

        if (s_preset_edit_idx < 0) {
            // 长按进入当前槽位自定义编辑模式
            s_preset_edit_idx = (int8_t)idx;
            s_preset_edit_temp = st.temp.presets[idx];
            s_preset_scroll_state.last_tick = lv_tick_get();
            if (s_ui_group) lv_group_set_editing(s_ui_group, true);
            lv_obj_clear_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);

            char st_buf[16];
            snprintf(st_buf, sizeof(st_buf), "EDIT M%u", (unsigned)(idx + 1));
            lv_label_set_text(s_preset_label_status, st_buf);
            lv_obj_set_style_text_color(s_preset_label_status, lv_color_hex(0xF5A623), LV_PART_MAIN | LV_STATE_DEFAULT);
            preset_update_button_visuals(st.temp.pid_target, st.heating.on, st.temp.presets);
            beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.05, 0.01, 1);
        } else {
            // 编辑中再次长按：取消本次修改并退出编辑
            preset_exit_edit_mode();
            preset_update_button_visuals(st.temp.pid_target, st.heating.on, st.temp.presets);
            beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.05, 0.02, 2);
        }
        return;
    }

    if (code == LV_EVENT_SHORT_CLICKED) {
        if (s_preset_edit_idx == (int8_t)idx) {
            // 编辑态短按：保存预设温度到 NVS 并退出编辑
            app_state_t st = {0};
            app_state_snapshot(&st);

            app_event_t ev = {.type = APP_EVENT_SET_TEMP_PRESET};
            ev.value.temp_preset.idx = idx;
            ev.value.temp_preset.temp_c = s_preset_edit_temp;
            (void)app_events_post(&ev, 0);

            uint16_t updated_presets[APP_TEMP_PRESET_COUNT];
            for (int i = 0; i < APP_TEMP_PRESET_COUNT; i++) {
                updated_presets[i] = st.temp.presets[i];
            }
            updated_presets[idx] = s_preset_edit_temp;

            preset_exit_edit_mode();
            preset_update_button_visuals(st.temp.pid_target, st.heating.on, updated_presets);
            beep(st.config.buzzer_note, calculate_buzzer_volume(st.config.buzzer_volume), 0.05, 0.01, 1);
            return;
        }

        if (s_preset_edit_idx < 0) {
            // 正常态短按：一键切换恒温目标温度并自动开启加热
            preset_apply_slot_and_heat(idx);
        }
        return;
    }

    if (code == LV_EVENT_KEY) {
        if (s_preset_edit_idx != (int8_t)idx) return;

        const uint32_t key = lv_event_get_key(e);
        const int dir = (key == LV_KEY_RIGHT) ? 1 : ((key == LV_KEY_LEFT) ? -1 : 0);
        if (dir == 0) return;

        const int step = slider_scroll_speed_get_step(&s_preset_scroll_state);
        int next_temp = (int)s_preset_edit_temp + dir * step;
        if (next_temp < APP_TEMP_PRESET_MIN_C) next_temp = APP_TEMP_PRESET_MIN_C;
        if (next_temp > APP_TEMP_PRESET_MAX_C) next_temp = APP_TEMP_PRESET_MAX_C;
        s_preset_edit_temp = (uint16_t)next_temp;

        char buf[16];
        snprintf(buf, sizeof(buf), "%u℃", (unsigned)s_preset_edit_temp);
        lv_label_set_text(s_preset_btn_val_labels[idx], buf);
        return;
    }
}

static void preset_page_create(lv_group_t *g) {
    s_preset_page = lv_obj_create(ui_Screen1);
    lv_obj_remove_style_all(s_preset_page);
    lv_obj_set_width(s_preset_page, 160);
    lv_obj_set_height(s_preset_page, 80);
    lv_obj_set_flex_flow(s_preset_page, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_preset_page, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(s_preset_page, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_PRESS_LOCK | LV_OBJ_FLAG_CLICK_FOCUSABLE |
                                         LV_OBJ_FLAG_GESTURE_BUBBLE | LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_SCROLL_ELASTIC |
                                         LV_OBJ_FLAG_SCROLL_MOMENTUM | LV_OBJ_FLAG_SCROLL_CHAIN);
    lv_obj_set_scrollbar_mode(s_preset_page, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_bg_color(s_preset_page, lv_color_hex(0x000000), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(s_preset_page, 255, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_left(s_preset_page, 3, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_right(s_preset_page, 3, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_top(s_preset_page, 3, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_bottom(s_preset_page, 4, LV_PART_MAIN | LV_STATE_DEFAULT);

    // 紧挨默认主界面（Page -2）右侧
    lv_obj_move_to_index(s_preset_page, lv_obj_get_index(ui_ContainerPageM2) + 1);

    // 顶部状态栏：当前/目标温度 + 运行/编辑状态
    lv_obj_t *top_bar = lv_obj_create(s_preset_page);
    lv_obj_remove_style_all(top_bar);
    lv_obj_set_width(top_bar, lv_pct(100));
    lv_obj_set_height(top_bar, 20);
    lv_obj_set_flex_flow(top_bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(top_bar, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_pad_left(top_bar, 2, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_right(top_bar, 2, LV_PART_MAIN | LV_STATE_DEFAULT);

    s_preset_label_temp = lv_label_create(top_bar);
    lv_label_set_text(s_preset_label_temp, "---/45℃");
    lv_obj_set_style_text_font(s_preset_label_temp, &ui_font_SmileySans15, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(s_preset_label_temp, lv_color_hex(0xDDDDDD), LV_PART_MAIN | LV_STATE_DEFAULT);

    s_preset_label_power = lv_label_create(top_bar);
    lv_label_set_text(s_preset_label_power, "0W");
    lv_obj_set_style_text_font(s_preset_label_power, &ui_font_NovaMono13, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(s_preset_label_power, lv_color_hex(0x777777), LV_PART_MAIN | LV_STATE_DEFAULT);

    s_preset_label_status = lv_label_create(top_bar);
    lv_label_set_text(s_preset_label_status, "空闲");
    lv_obj_set_style_text_font(s_preset_label_status, &ui_font_SmileySans15, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(s_preset_label_status, lv_color_hex(0x999999), LV_PART_MAIN | LV_STATE_DEFAULT);

    // 底部 3 个记忆温度槽按钮
    lv_obj_t *btn_row = lv_obj_create(s_preset_page);
    lv_obj_remove_style_all(btn_row);
    lv_obj_set_width(btn_row, lv_pct(100));
    lv_obj_set_height(btn_row, 50);
    lv_obj_set_flex_flow(btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(btn_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_clear_flag(btn_row, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    static const char *const k_slot_names[APP_TEMP_PRESET_COUNT] = {"M1", "M2", "M3"};
    for (int i = 0; i < APP_TEMP_PRESET_COUNT; i++) {
        lv_obj_t *btn = lv_btn_create(btn_row);
        s_preset_btns[i] = btn;
        lv_obj_set_width(btn, 49);
        lv_obj_set_height(btn, 48);
        lv_obj_set_flex_flow(btn, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(btn, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_SCROLL_ON_FOCUS);
        lv_obj_clear_flag(btn, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_radius(btn, 5, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x252525), LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_bg_opa(btn, 255, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_border_width(btn, 1, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_border_color(btn, lv_color_hex(0x3A3A3A), LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_border_opa(btn, 255, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_border_width(btn, 2, LV_PART_MAIN | LV_STATE_FOCUSED);
        lv_obj_set_style_border_color(btn, lv_color_hex(0x5299B3), LV_PART_MAIN | LV_STATE_FOCUSED);
        lv_obj_set_style_outline_width(btn, 0, LV_PART_MAIN | LV_STATE_FOCUSED);
        lv_obj_set_style_outline_pad(btn, 0, LV_PART_MAIN | LV_STATE_FOCUSED);
        lv_obj_set_style_pad_all(btn, 2, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_pad_row(btn, 2, LV_PART_MAIN | LV_STATE_DEFAULT);

        lv_obj_t *lbl_name = lv_label_create(btn);
        lv_label_set_text(lbl_name, k_slot_names[i]);
        lv_obj_set_style_text_font(lbl_name, &ui_font_NovaMono13, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_text_color(lbl_name, lv_color_hex(0x88C0D0), LV_PART_MAIN | LV_STATE_DEFAULT);

        lv_obj_t *lbl_val = lv_label_create(btn);
        s_preset_btn_val_labels[i] = lbl_val;
        lv_label_set_text(lbl_val, "100℃");
        lv_obj_set_style_text_font(lbl_val, &ui_font_NovaMono13, LV_PART_MAIN | LV_STATE_DEFAULT);
        lv_obj_set_style_text_color(lbl_val, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_DEFAULT);

        lv_group_add_obj(g, btn);
        lv_obj_add_event_cb(btn, preset_btn_event_cb, LV_EVENT_FOCUSED, (void *)(uintptr_t)i);
        lv_obj_add_event_cb(btn, preset_btn_event_cb, LV_EVENT_SHORT_CLICKED, (void *)(uintptr_t)i);
        lv_obj_add_event_cb(btn, preset_btn_event_cb, LV_EVENT_LONG_PRESSED, (void *)(uintptr_t)i);
        lv_obj_add_event_cb(btn, preset_btn_event_cb, LV_EVENT_KEY, (void *)(uintptr_t)i);
    }
}

void app_ui_preset_render(float real_temp, uint16_t target_temp, float power_w, bool heating_on, const uint16_t *presets) {
    if (s_preset_page == NULL) return;

    char buf[24];
    if (isfinite(real_temp)) {
        snprintf(buf, sizeof(buf), "%d/%u℃", (int)lroundf(real_temp), (unsigned)target_temp);
    } else {
        snprintf(buf, sizeof(buf), "---/%u℃", (unsigned)target_temp);
    }
    lv_label_set_text(s_preset_label_temp, buf);

    if (s_preset_label_power != NULL) {
        if (isfinite(power_w) && power_w >= 0.0f) {
            snprintf(buf, sizeof(buf), "%dW", (int)lroundf(power_w));
            lv_obj_set_style_text_color(s_preset_label_power,
                                        power_w >= 1.0f ? lv_color_hex(0xF5A623) : lv_color_hex(0x777777),
                                        LV_PART_MAIN | LV_STATE_DEFAULT);
        } else {
            snprintf(buf, sizeof(buf), "--W");
            lv_obj_set_style_text_color(s_preset_label_power, lv_color_hex(0x777777), LV_PART_MAIN | LV_STATE_DEFAULT);
        }
        lv_label_set_text(s_preset_label_power, buf);
    }

    if (s_preset_edit_idx >= 0) {
        snprintf(buf, sizeof(buf), "EDIT M%d", (int)s_preset_edit_idx + 1);
        lv_label_set_text(s_preset_label_status, buf);
        lv_obj_set_style_text_color(s_preset_label_status, lv_color_hex(0xF5A623), LV_PART_MAIN | LV_STATE_DEFAULT);
    } else if (heating_on) {
        lv_label_set_text(s_preset_label_status, "加热");
        lv_obj_set_style_text_color(s_preset_label_status, lv_color_hex(0x1AD1B2), LV_PART_MAIN | LV_STATE_DEFAULT);
    } else {
        lv_label_set_text(s_preset_label_status, "空闲");
        lv_obj_set_style_text_color(s_preset_label_status, lv_color_hex(0x999999), LV_PART_MAIN | LV_STATE_DEFAULT);
    }

    preset_update_button_visuals(target_temp, heating_on, presets);
}

static void info_page_event_cb(lv_event_t *e) {
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_SHORT_CLICKED) {
        if (s_ui_group == NULL || ui_ContainerPage5 == NULL) return;
        bool editing = lv_group_get_editing(s_ui_group);
        if (!editing) {
            // 仅当内容超出屏幕高度需要滚动时，短按进入滚轮上下滚动模式
            if (lv_obj_get_scroll_bottom(ui_ContainerPage5) > 0 || lv_obj_get_scroll_top(ui_ContainerPage5) > 0) {
                lv_group_set_editing(s_ui_group, true);
                lv_obj_clear_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);
            }
        } else {
            lv_group_set_editing(s_ui_group, false);
            lv_obj_add_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);
        }
        return;
    }
    if (code == LV_EVENT_KEY) {
        if (s_ui_group == NULL || !lv_group_get_editing(s_ui_group) || ui_ContainerPage5 == NULL) return;
        const uint32_t key = lv_event_get_key(e);
        if (key == LV_KEY_RIGHT) {
            lv_obj_scroll_by(ui_ContainerPage5, 0, -16, LV_ANIM_ON);
        } else if (key == LV_KEY_LEFT) {
            lv_obj_scroll_by(ui_ContainerPage5, 0, 16, LV_ANIM_ON);
        }
        return;
    }
    if (code == LV_EVENT_DEFOCUSED) {
        if (s_ui_group) lv_group_set_editing(s_ui_group, false);
        lv_obj_add_flag(ui_Screen1, LV_OBJ_FLAG_SCROLLABLE);
    }
}

void app_lvgl_display(void) {
    bsp_display_lock(0);

    lv_group_t *g = lv_group_create();
    s_ui_group = g;
    lv_indev_set_group(bsp_display_get_input_dev(), g);
    lv_group_set_wrap(g, false);  // 禁用循环滚动

    ui_init();

    lv_disp_t *dispp = lv_disp_get_default();
    // lv_theme_t *theme = lv_theme_default_init(dispp, lv_color_hex(0x76DAFF), lv_color_hex(0xF784B6), true, LV_FONT_DEFAULT);
    lv_theme_t *theme = lv_theme_default_init(dispp, lv_color_hex(0x5299B3), lv_color_hex(0xF784B6), true, LV_FONT_DEFAULT);
    lv_disp_set_theme(dispp, theme);

    lv_obj_set_scroll_snap_x(ui_Screen1, LV_SCROLL_SNAP_CENTER);
    // lv_obj_set_scroll_snap_y(ui_Screen1, LV_SCROLL_SNAP_CENTER);

    // Page -1
    lv_chart_set_update_mode(ui_Chart1, LV_CHART_UPDATE_MODE_SHIFT);
    ui_Chart1_series_1 = lv_chart_add_series(ui_Chart1, lv_color_hex(0x85BFD5), LV_CHART_AXIS_PRIMARY_Y);
    // ui_Chart1_series_2 = lv_chart_add_series(ui_Chart1, lv_color_hex(0xF784B6), LV_CHART_AXIS_SECONDARY_Y);
    ui_Chart1_series_2 = lv_chart_add_series(ui_Chart1, lv_color_hex(0xCD6D96), LV_CHART_AXIS_SECONDARY_Y);
    // Smoother-looking line + visible round points at each sample (not true AA; depends on LVGL config).
    lv_obj_set_style_line_width(ui_Chart1, 1, LV_PART_ITEMS | LV_STATE_DEFAULT);
    lv_obj_set_style_line_rounded(ui_Chart1, true, LV_PART_ITEMS | LV_STATE_DEFAULT);
    lv_obj_set_style_size(ui_Chart1, 0, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_set_style_radius(ui_Chart1, LV_RADIUS_CIRCLE, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(ui_Chart1, LV_OPA_COVER, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_obj_add_event_cb(ui_Chart1, chart_draw_event_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);
    lv_group_add_obj(g, ui_ButtonChartRestart);
    lv_obj_add_event_cb(ui_ButtonChartRestart, chart_clicked_event_cb, LV_EVENT_CLICKED, NULL);

    // REFLOW
    // Important: LVGL chart enters "crowded mode" when point_cnt >= chart_width_px, and in that mode it won't send
    // LV_EVENT_DRAW_PART_BEGIN for LV_CHART_DRAW_PART_LINE_AND_POINT (so the faded-area effect can't work).
    // Keep point_cnt < 160px so we can draw the shaded area like lv_example_chart_5.
    lv_chart_set_point_count(ui_ReflowRunChart, 150);

    lv_chart_set_update_mode(ui_ReflowRunChart, LV_CHART_UPDATE_MODE_SHIFT);
    ui_ReflowRunChart_series_tset = lv_chart_add_series(ui_ReflowRunChart, lv_color_hex(0x85BFD5), LV_CHART_AXIS_PRIMARY_Y);
    ui_ReflowRunChart_series_temp = lv_chart_add_series(ui_ReflowRunChart, lv_color_hex(0xCD6D96), LV_CHART_AXIS_PRIMARY_Y);
    lv_obj_set_style_line_width(ui_ReflowRunChart, 1, LV_PART_ITEMS | LV_STATE_DEFAULT);
    lv_obj_set_style_line_rounded(ui_ReflowRunChart, false, LV_PART_ITEMS | LV_STATE_DEFAULT);
    // Thinnest look: no point markers (otherwise dense points visually thicken the line).
    lv_obj_set_style_size(ui_ReflowRunChart, 0, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    lv_chart_set_all_value(ui_ReflowRunChart, ui_ReflowRunChart_series_temp, LV_CHART_POINT_NONE);
    lv_obj_add_event_cb(ui_ReflowRunChart, reflow_chart_draw_event_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);
    lv_obj_add_event_cb(ui_ReflowRunChart, reflow_chart_draw_event_cb, LV_EVENT_DRAW_PART_END, NULL);
    reflow_hint_set("");

    lv_group_add_obj(g, ui_ButtonReflowRunSelect);
    lv_obj_add_event_cb(ui_ButtonReflowRunSelect, button_reflow_select_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_ButtonReflowRunSelect, button_reflow_select_event_cb, LV_EVENT_KEY, NULL);
    lv_group_add_obj(g, ui_ButtonReflowRunEdit);
    lv_obj_add_event_cb(ui_ButtonReflowRunEdit, button_reflow_edit_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_ButtonReflowRunEdit, button_reflow_edit_event_cb, LV_EVENT_KEY, NULL);
    lv_obj_add_event_cb(ui_ButtonReflowRunEdit, button_reflow_edit_event_cb, LV_EVENT_LONG_PRESSED, NULL);
    lv_group_add_obj(g, ui_ButtonReflowRunStart);
    lv_obj_add_event_cb(ui_ButtonReflowRunStart, button_reflow_start_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_ButtonReflowRunStart, button_reflow_start_event_cb, LV_EVENT_LONG_PRESSED, NULL);
    // Page 0
    lv_group_add_obj(g, ui_ButtonHeatingToggle);
    lv_obj_add_event_cb(ui_ButtonHeatingToggle, button_heating_toggle_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    // Page -2
    lv_group_add_obj(g, ui_ContainerPageM2);
    lv_obj_add_event_cb(ui_ContainerPageM2, button_heating_toggle_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    // Page Preset (M1 / M2 / M3)
    preset_page_create(g);
    lv_obj_scroll_to_view_recursive(ui_ContainerPageM2, LV_ANIM_OFF);
    lv_group_focus_obj(ui_ContainerPageM2);
    // Page 1
    lv_group_add_obj(g, ui_SliderSetTemp);
    lv_obj_add_event_cb(ui_SliderSetTemp, slider_set_temp_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetTemp, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetKp);
    lv_obj_add_event_cb(ui_SliderSetKp, slider_set_kp_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetKp, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetKi);
    lv_obj_add_event_cb(ui_SliderSetKi, slider_set_ki_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetKi, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetKd);
    lv_obj_add_event_cb(ui_SliderSetKd, slider_set_kd_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetKd, NULL, LV_STATE_EDITED);
    // Page 2
    lv_group_add_obj(g, ui_SliderSetMaxPower);
    lv_obj_add_event_cb(ui_SliderSetMaxPower, slider_set_max_power_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetMaxPower, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetRPcb);
    lv_obj_add_event_cb(ui_SliderSetRPcb, slider_set_rpcb_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetRPcb, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetRDiv);
    lv_obj_add_event_cb(ui_SliderSetRDiv, slider_set_rdiv_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetRDiv, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetADCOffset);
    lv_obj_add_event_cb(ui_SliderSetADCOffset, slider_set_adc_offset_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetADCOffset, NULL, LV_STATE_EDITED);
    // Page 4
    lv_group_add_obj(g, ui_SliderSetMinVolt);
    lv_obj_add_event_cb(ui_SliderSetMinVolt, slider_set_min_volt_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetMinVolt, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetShuntR);
    lv_obj_add_event_cb(ui_SliderSetShuntR, slider_set_shunt_r_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetShuntR, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetSoftStartTime);
    lv_obj_add_event_cb(ui_SliderSetSoftStartTime, slider_set_soft_start_time_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetSoftStartTime, NULL, LV_STATE_EDITED);
    // Page 3
    lv_group_add_obj(g, ui_SliderSetBL);
    lv_obj_add_event_cb(ui_SliderSetBL, slider_set_bl_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetBL, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetVol);
    lv_obj_add_event_cb(ui_SliderSetVol, slider_set_vol_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetVol, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetNote);
    lv_obj_add_event_cb(ui_SliderSetNote, slider_set_note_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetNote, NULL, LV_STATE_EDITED);
    lv_group_add_obj(g, ui_SliderSetTiltThreshold);
    lv_obj_add_event_cb(ui_SliderSetTiltThreshold, slider_set_tilt_threshold_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_remove_style(ui_SliderSetTiltThreshold, NULL, LV_STATE_EDITED);
    // Page 5 (Info 页：禁用自动循环滚动，紧凑排版一页全显；内容超出时短按进入滚轮上下滚动)
    lv_label_set_long_mode(ui_LabelPDInfo, LV_LABEL_LONG_WRAP);
    lv_obj_set_height(ui_LabelPDInfo, LV_SIZE_CONTENT);
    lv_obj_set_width(ui_LabelPDInfo, lv_pct(100));
    lv_obj_set_style_text_font(ui_LabelPDInfo, &ui_font_SmileySans15, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_align(ui_LabelPDInfo, LV_TEXT_ALIGN_LEFT, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(ui_LabelPDInfo, lv_color_hex(0xCCCCCC), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_line_space(ui_LabelPDInfo, 1, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_left(ui_ContainerPage5, 4, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_right(ui_ContainerPage5, 3, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_top(ui_ContainerPage5, 4, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_bottom(ui_ContainerPage5, 4, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_scrollbar_mode(ui_ContainerPage5, LV_SCROLLBAR_MODE_AUTO);
    lv_obj_add_flag(ui_ContainerPage5, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ui_ContainerPage5, info_page_event_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_ContainerPage5, info_page_event_cb, LV_EVENT_KEY, NULL);
    lv_obj_add_event_cb(ui_ContainerPage5, info_page_event_cb, LV_EVENT_DEFOCUSED, NULL);
    lv_group_add_obj(g, ui_ContainerPage5);

    bsp_display_unlock();

    // 应用用户自定义的滚轮页面显示、顺序与主页
    app_ui_apply_page_layout();

    // UI background tasks (single writer for LVGL updates)
    app_ui_render_start();
    app_ui_data_record_start();
}

static lv_obj_t *ui_get_page_container(uint8_t page_id) {
    switch (page_id) {
        case 0: return ui_ContainerPageM1;
        case 1: return ui_ContainerPageReflowRun;
        case 2: return ui_ContainerPage0;
        case 3: return ui_ContainerPageM2;
        case 4: return s_preset_page;
        case 5: return ui_ContainerPage1;
        case 6: return ui_ContainerPage2;
        case 7: return ui_ContainerPage4;
        case 8: return ui_ContainerPage3;
        case 9: return ui_ContainerPage5;
        default: return NULL;
    }
}

static lv_obj_t *ui_add_page_widgets_to_group(lv_group_t *g, uint8_t page_id) {
    switch (page_id) {
        case 0:
            lv_group_add_obj(g, ui_ButtonChartRestart);
            return ui_ButtonChartRestart;
        case 1:
            lv_group_add_obj(g, ui_ButtonReflowRunSelect);
            lv_group_add_obj(g, ui_ButtonReflowRunEdit);
            lv_group_add_obj(g, ui_ButtonReflowRunStart);
            return ui_ButtonReflowRunSelect;
        case 2:
            lv_group_add_obj(g, ui_ButtonHeatingToggle);
            return ui_ButtonHeatingToggle;
        case 3:
            lv_group_add_obj(g, ui_ContainerPageM2);
            return ui_ContainerPageM2;
        case 4:
            for (int i = 0; i < APP_TEMP_PRESET_COUNT; i++) {
                if (s_preset_btns[i]) lv_group_add_obj(g, s_preset_btns[i]);
            }
            return s_preset_btns[0];
        case 5:
            lv_group_add_obj(g, ui_SliderSetTemp);
            lv_group_add_obj(g, ui_SliderSetKp);
            lv_group_add_obj(g, ui_SliderSetKi);
            lv_group_add_obj(g, ui_SliderSetKd);
            return ui_SliderSetTemp;
        case 6:
            lv_group_add_obj(g, ui_SliderSetMaxPower);
            lv_group_add_obj(g, ui_SliderSetRPcb);
            lv_group_add_obj(g, ui_SliderSetRDiv);
            lv_group_add_obj(g, ui_SliderSetADCOffset);
            return ui_SliderSetMaxPower;
        case 7:
            lv_group_add_obj(g, ui_SliderSetMinVolt);
            lv_group_add_obj(g, ui_SliderSetShuntR);
            lv_group_add_obj(g, ui_SliderSetSoftStartTime);
            return ui_SliderSetMinVolt;
        case 8:
            lv_group_add_obj(g, ui_SliderSetBL);
            lv_group_add_obj(g, ui_SliderSetVol);
            lv_group_add_obj(g, ui_SliderSetNote);
            lv_group_add_obj(g, ui_SliderSetTiltThreshold);
            return ui_SliderSetBL;
        case 9:
            lv_group_add_obj(g, ui_ContainerPage5);
            return ui_ContainerPage5;
        default:
            return NULL;
    }
}

void app_ui_apply_page_layout(void) {
    if (s_ui_group == NULL || ui_Screen1 == NULL) return;

    app_state_t st = {0};
    app_state_snapshot(&st);

    uint16_t mask = st.config.ui_page_mask & APP_UI_PAGE_MASK_ALL;
    if (mask == 0) mask = (uint16_t)(1U << APP_UI_DEFAULT_HOME_PAGE);

    bsp_display_lock(0);

    lv_group_set_editing(s_ui_group, false);
    lv_group_remove_all_objs(s_ui_group);

    lv_obj_t *home_focus = NULL;
    lv_obj_t *home_cont = NULL;
    lv_obj_t *first_focus = NULL;
    lv_obj_t *first_cont = NULL;

    for (int i = 0; i < APP_UI_PAGE_COUNT; i++) {
        uint8_t pid = st.config.ui_page_order[i];
        lv_obj_t *cont = ui_get_page_container(pid);
        if (cont == NULL) continue;

        lv_obj_move_to_index(cont, i);
        if (mask & (1U << pid)) {
            lv_obj_clear_flag(cont, LV_OBJ_FLAG_HIDDEN);
            lv_obj_t *w = ui_add_page_widgets_to_group(s_ui_group, pid);
            if (first_focus == NULL) {
                first_focus = w;
                first_cont = cont;
            }
            if (pid == st.config.ui_home_page) {
                home_focus = w;
                home_cont = cont;
            }
        } else {
            lv_obj_add_flag(cont, LV_OBJ_FLAG_HIDDEN);
        }
    }

    lv_obj_t *target_focus = home_focus ? home_focus : first_focus;
    lv_obj_t *target_cont = home_cont ? home_cont : first_cont;
    if (target_cont != NULL) {
        lv_obj_update_layout(ui_Screen1);
        lv_obj_scroll_to_view_recursive(target_cont, LV_ANIM_OFF);
    }
    if (target_focus != NULL) {
        lv_group_focus_obj(target_focus);
    }

    bsp_display_unlock();
}

void update_slider_and_label(lv_obj_t *label, lv_obj_t *slider, const char *format, int value) {
    char buf[32];
    snprintf(buf, sizeof(buf), format, value);
    lv_label_set_text(label, buf);
    lv_slider_set_value(slider, value, LV_ANIM_OFF);
}

void lvgl_widgets_values_init(void) {
    app_state_t st = {0};
    app_state_snapshot(&st);

    bsp_display_lock(0);

    // test ui
    char buf0[16];
    snprintf(buf0, sizeof(buf0), "%d℃", st.temp.pid_target);
    lv_label_set_text(ui_LabelRealTemp3, buf0);

    update_slider_and_label(ui_LabelSetKp, ui_SliderSetKp, "%d", (uint16_t)st.temp.pid.kp);
    update_slider_and_label(ui_LabelSetKd, ui_SliderSetKd, "%d", (uint16_t)st.temp.pid.kd);
    update_slider_and_label(ui_LabelSetTemp, ui_SliderSetTemp, "%d℃", st.temp.pid_target);
    update_slider_and_label(ui_LabelSetMaxPower, ui_SliderSetMaxPower, "%dW", st.heating.supply_max_power);
    update_slider_and_label(ui_LabelSetRDiv, ui_SliderSetRDiv, "%dR", st.adc.upper_div_r);
    update_slider_and_label(ui_LabelSetADCOffset, ui_SliderSetADCOffset, "%+dmV", st.adc.offset);
    update_slider_and_label(ui_LabelSetBL, ui_SliderSetBL, "%d%%", st.config.brightness);
    update_slider_and_label(ui_LabelSetVol, ui_SliderSetVol, "%d%%", st.config.buzzer_volume);
    update_slider_and_label(ui_LabelSetNote, ui_SliderSetNote, "%d", st.config.buzzer_note);
    update_slider_and_label(ui_LabelSetTiltThreshold, ui_SliderSetTiltThreshold, "%d°", st.lis2dh12.tilt_threshold);
    update_slider_and_label(ui_LabelSetShuntR, ui_SliderSetShuntR, "%dmR", st.power.shunt_res);
    update_slider_and_label(ui_LabelSetMinVolt, ui_SliderSetMinVolt, "%dV", st.power.min_voltage);
    update_slider_and_label(ui_LabelSetSoftStartTime, ui_SliderSetSoftStartTime, "%ds", (int)st.heating.soft_start_time_s);

    // PID Ki uses fractional value; show 3 decimals and map to the integer slider (x1000).
    char buf_ki[16];
    snprintf(buf_ki, sizeof(buf_ki), "%.3f", (double)st.temp.pid.ki);
    lv_label_set_text(ui_LabelSetKi, buf_ki);
    int ki_slider = (int)lroundf(st.temp.pid.ki * 1000.0f);
    if (ki_slider < 0) ki_slider = 0;
    if (ki_slider > 300) ki_slider = 300; // matches ui_SliderSetKi range in generated UI
    lv_slider_set_value(ui_SliderSetKi, ki_slider, LV_ANIM_OFF);

    // pcb_r_at_20c float 特殊处理一下
    char buf[16];
    snprintf(buf, sizeof(buf), "%.2fR", (float)st.heating.pcb_r_at_20c / 100.0f);
    lv_label_set_text(ui_LabelSetRPcb, buf);
    lv_slider_set_value(ui_SliderSetRPcb, st.heating.pcb_r_at_20c, LV_ANIM_OFF);

    // 初始化记忆温度槽显示
    app_ui_preset_render(st.temp.pt1000, st.temp.pid_target, st.power.power, st.heating.on, st.temp.presets);

    bsp_display_unlock();
}

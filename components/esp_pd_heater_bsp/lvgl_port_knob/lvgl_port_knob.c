/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lvgl_port_knob.h"

#include <stdlib.h>

#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "LVGL";

/*******************************************************************************
 * Types definitions
 *******************************************************************************/

typedef struct {
    knob_handle_t knob_handle;  /* Encoder knob handlers */
    button_handle_t btn_handle; /* Encoder button handlers */
    lv_indev_drv_t indev_drv;   /* LVGL input device driver */
    bool btn_enter;             /* Encoder button enter state */
    bool swallow_btn;           /* Swallow current press+release after wake */
} _lvgl_port_encoder_ctx_t;

__attribute__((weak)) bool bsp_encoder_input_hook(bool is_btn, bool pressed) {
    (void)is_btn;
    (void)pressed;
    return false;
}

/*******************************************************************************
 * Function definitions
 *******************************************************************************/

extern esp_err_t bsp_buzzer_beep_encoder(void);

static void _lvgl_port_encoder_read(lv_indev_drv_t *indev_drv, lv_indev_data_t *data);
static void _lvgl_port_encoder_btn_down_handler(void *arg, void *arg2);
static void _lvgl_port_encoder_btn_up_handler(void *arg, void *arg2);

/*******************************************************************************
 * Public API functions
 *******************************************************************************/

lv_indev_t *_lvgl_port_add_encoder(const _lvgl_port_encoder_cfg_t *encoder_cfg) {
    esp_err_t ret = ESP_OK;
    lv_indev_t *indev = NULL;
    assert(encoder_cfg != NULL);
    assert(encoder_cfg->disp != NULL);

    /* Encoder context */
    _lvgl_port_encoder_ctx_t *encoder_ctx = calloc(1, sizeof(_lvgl_port_encoder_ctx_t));
    if (encoder_ctx == NULL) {
        ESP_LOGE(TAG, "Not enough memory for encoder context allocation!");
        return NULL;
    }

    /* Encoder_a/b */
    if (encoder_cfg->encoder_a_b == NULL) {
        ret = ESP_ERR_INVALID_ARG;
        ESP_LOGE(TAG, "encoder_a_b config is NULL");
        goto err;
    }
    encoder_ctx->knob_handle = iot_knob_create(encoder_cfg->encoder_a_b);
    ESP_GOTO_ON_FALSE(encoder_ctx->knob_handle, ESP_ERR_NO_MEM, err, TAG, "Not enough memory for knob create!");

    /* Encoder Enter */
    if (encoder_cfg->encoder_enter != NULL) {
        encoder_ctx->btn_handle = iot_button_create(encoder_cfg->encoder_enter);
        ESP_GOTO_ON_FALSE(encoder_ctx->btn_handle, ESP_ERR_NO_MEM, err, TAG, "Not enough memory for button create!");

        ret = iot_button_register_cb(encoder_ctx->btn_handle, BUTTON_PRESS_DOWN, _lvgl_port_encoder_btn_down_handler, encoder_ctx);
        ESP_GOTO_ON_ERROR(ret, err, TAG, "register BUTTON_PRESS_DOWN failed");
        ret = iot_button_register_cb(encoder_ctx->btn_handle, BUTTON_PRESS_UP, _lvgl_port_encoder_btn_up_handler, encoder_ctx);
        ESP_GOTO_ON_ERROR(ret, err, TAG, "register BUTTON_PRESS_UP failed");
    }

    encoder_ctx->btn_enter = false;

    /* Register a encoder input device */
    lv_indev_drv_init(&encoder_ctx->indev_drv);
    encoder_ctx->indev_drv.type = LV_INDEV_TYPE_ENCODER;
    encoder_ctx->indev_drv.disp = encoder_cfg->disp;
    encoder_ctx->indev_drv.read_cb = _lvgl_port_encoder_read;
    encoder_ctx->indev_drv.user_data = encoder_ctx;
    indev = lv_indev_drv_register(&encoder_ctx->indev_drv);
    ESP_GOTO_ON_FALSE(indev != NULL, ESP_FAIL, err, TAG, "lv_indev_drv_register failed");

err:
    if (ret != ESP_OK) {
        if (encoder_ctx->knob_handle != NULL) {
            iot_knob_delete(encoder_ctx->knob_handle);
        }

        if (encoder_ctx->btn_handle != NULL) {
            iot_button_delete(encoder_ctx->btn_handle);
        }

        if (encoder_ctx != NULL) {
            free(encoder_ctx);
        }
    }
    return indev;
}

/*******************************************************************************
 * Private functions
 *******************************************************************************/

static void _lvgl_port_encoder_read(lv_indev_drv_t *indev_drv, lv_indev_data_t *data) {
    static int32_t last_v = 0;

    assert(indev_drv);
    _lvgl_port_encoder_ctx_t *ctx = (_lvgl_port_encoder_ctx_t *)indev_drv->user_data;
    assert(ctx);

    int32_t invd = iot_knob_get_count_value(ctx->knob_handle);
    knob_event_t event = iot_knob_get_event(ctx->knob_handle);

    if (last_v ^ invd) {
        last_v = invd;
        data->enc_diff = (KNOB_LEFT == event) ? (-1) : ((KNOB_RIGHT == event) ? (1) : (0));
        if (data->enc_diff != 0 && bsp_encoder_input_hook(false, false)) {
            data->enc_diff = 0;
        }
    } else {
        data->enc_diff = 0;
    }
    data->state = (true == ctx->btn_enter) ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

static void _lvgl_port_encoder_btn_down_handler(void *arg, void *arg2) {
    _lvgl_port_encoder_ctx_t *ctx = (_lvgl_port_encoder_ctx_t *)arg2;
    button_handle_t button = (button_handle_t)arg;
    if (ctx && button) {
        /* ENTER */
        if (button == ctx->btn_handle) {
            bsp_buzzer_beep_encoder();
            if (bsp_encoder_input_hook(true, true)) {
                ctx->swallow_btn = true;
                ctx->btn_enter = false;
            } else {
                ctx->swallow_btn = false;
                ctx->btn_enter = true;
            }
        }
    }
}

static void _lvgl_port_encoder_btn_up_handler(void *arg, void *arg2) {
    _lvgl_port_encoder_ctx_t *ctx = (_lvgl_port_encoder_ctx_t *)arg2;
    button_handle_t button = (button_handle_t)arg;
    if (ctx && button) {
        /* ENTER */
        if (button == ctx->btn_handle) {
            if (ctx->swallow_btn) {
                ctx->swallow_btn = false;
                ctx->btn_enter = false;
            } else {
                ctx->btn_enter = false;
            }
        }
    }
}

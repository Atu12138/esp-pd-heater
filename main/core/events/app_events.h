#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"

typedef enum {
    APP_EVENT_SET_HEATING = 0,
    APP_EVENT_FORCE_STOP_HEATING,

    APP_EVENT_SET_PID_TARGET,
    APP_EVENT_SET_TEMP_PRESET,
    APP_EVENT_SET_PID_KP,
    APP_EVENT_SET_PID_KI,
    APP_EVENT_SET_PID_KD,

    APP_EVENT_SET_SUPPLY_MAX_POWER,
    APP_EVENT_SET_PCB_R_AT_20C,
    APP_EVENT_SET_UPPER_DIV_R,
    APP_EVENT_SET_ADC_OFFSET,

    APP_EVENT_SET_BRIGHTNESS,
    APP_EVENT_SET_BUZZER_VOLUME,
    APP_EVENT_SET_BUZZER_NOTE,

    APP_EVENT_SET_TILT_THRESHOLD,
    APP_EVENT_SET_SHUNT_RES,
    APP_EVENT_SET_MIN_VOLTAGE,
    APP_EVENT_SET_SOFT_START_TIME,
    APP_EVENT_SET_AUTO_OFF_MIN,
    APP_EVENT_SET_AUTO_PD_POWER,
    APP_EVENT_SET_SCREEN_SLEEP_S,

    APP_EVENT_REFLOW_SET_PROFILE,
    APP_EVENT_REFLOW_START,
    APP_EVENT_REFLOW_PAUSE,
    APP_EVENT_REFLOW_STOP,
    APP_EVENT_REFLOW_EDIT_POINT,
    APP_EVENT_REFLOW_RESET_PROFILE,

    APP_EVENT_DATA_RECORD_RESTART,
} app_event_type_t;

typedef enum {
    APP_STOP_REASON_UNKNOWN = 0,
    APP_STOP_REASON_TILT,
    APP_STOP_REASON_OVERTEMP,
    APP_STOP_REASON_UNDERVOLTAGE,
    APP_STOP_REASON_TIMEOUT,
} app_stop_reason_t;

typedef struct {
    app_event_type_t type;
    app_stop_reason_t reason;  // only for stop events
    union {
        bool b;
        uint8_t u8;
        uint16_t u16;
        int16_t i16;
        float f;
        struct {
            uint8_t idx;
            uint16_t temp_c;
        } temp_preset;
        struct {
            uint8_t profile_id;  // 0..2
            uint8_t point_idx;   // 0..7
            uint16_t t_s;
            int16_t temp_c;
        } reflow_point;
    } value;
} app_event_t;

void app_events_init(void);
bool app_events_post(const app_event_t *event, TickType_t ticks_to_wait);
bool app_events_receive(app_event_t *event, TickType_t ticks_to_wait);

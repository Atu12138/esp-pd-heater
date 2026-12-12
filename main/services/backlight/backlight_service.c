#include "app_services.h"

#include <stdbool.h>
#include <stdint.h>

#include "app_state.h"
#include "bsp/esp-bsp.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static volatile bool s_screen_asleep = false;
static volatile bool s_wake_requested = false;
static volatile int64_t s_last_activity_us = 0;

void app_screen_wake(void) {
    s_last_activity_us = esp_timer_get_time();
    if (s_screen_asleep) {
        s_wake_requested = true;
    }
}

bool app_screen_is_asleep(void) {
    return s_screen_asleep;
}

// Override weak hook in lvgl_port_knob.c:
// - While asleep: swallow knob turns; button press wakes screen & swallows that press+release.
// - While awake: any knob/button activity resets standby timer.
bool bsp_encoder_input_hook(bool is_btn, bool pressed) {
    if (s_screen_asleep) {
        if (!is_btn || pressed) {
            app_screen_wake();
        }
        return true;  // swallow wake event while asleep
    }
    s_last_activity_us = esp_timer_get_time();
    return false;
}

static void backlight_task(void *pvParameter) {
    (void)pvParameter;
    vTaskDelay(pdMS_TO_TICKS(200));

    app_state_t st = {0};
    app_state_snapshot(&st);
    s_last_activity_us = esp_timer_get_time();
    s_screen_asleep = false;
    s_wake_requested = false;
    bsp_display_brightness_set(st.config.brightness, 1000);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));
        app_state_snapshot(&st);
        const int64_t now_us = esp_timer_get_time();

        // Heating always keeps screen awake (and wakes it if started from web while asleep).
        if (st.heating.on) {
            s_last_activity_us = now_us;
            if (s_screen_asleep) {
                s_wake_requested = true;
            }
        }

        if (s_wake_requested) {
            s_wake_requested = false;
            if (s_screen_asleep) {
                s_screen_asleep = false;
                bsp_display_brightness_set(st.config.brightness, 200);
            }
            continue;
        }

        const uint16_t sleep_s = st.config.screen_sleep_s;
        if (sleep_s == 0) {
            if (s_screen_asleep) {
                s_screen_asleep = false;
                bsp_display_brightness_set(st.config.brightness, 200);
            }
            continue;
        }

        if (!s_screen_asleep && !st.heating.on) {
            const int64_t idle_us = now_us - s_last_activity_us;
            if (idle_us >= (int64_t)sleep_s * 1000000LL) {
                s_screen_asleep = true;
                bsp_display_brightness_set(0, 400);
            }
        }
    }
}

void app_service_backlight_start(void) {
    xTaskCreate(backlight_task, "backlight_mgr", 2560, NULL, 3, NULL);
}

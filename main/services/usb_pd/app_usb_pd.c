#include "app_usb_pd.h"

#include <math.h>
#include <string.h>

#include "Adafruit_HUSB238.h"
#include "app_events.h"
#include "app_strbuf.h"
#include "app_state.h"
#include "wifi_web_service.h"
#include "ch32x035_pd.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define TAG "usb_pd"

typedef struct {
    pd_chip_type_t chip_type;  // 芯片类型
    bool is_attached;          // 是否连接
    bool is_cc2;               // 是否CC2连接
    pd_voltage_t max_voltage;  // 最大支持电压
    uint8_t detected_volt_v;   // 识别到的PD电压(V)
    uint16_t detected_curr_ma; // 识别到的PD电流(mA)
    uint16_t detected_power_w; // 识别到的PD功率(W)
    uint16_t last_applied_w;   // 上次自动应用的功率(W)
    char info_text[512];       // 状态信息文本
    SemaphoreHandle_t info_text_mutex;
    i2c_bus_handle_t i2c_bus;
    void *chip_handle;  // 芯片句柄(husb238或ch32x035)
} pd_state_t;

static pd_state_t pd_state = {0};

// 电压值映射表
static const uint8_t voltage_map[] = {5, 9, 12, 15, 18, 20};

static uint8_t husb238_volt_to_v(HUSB238_VoltageSetting v) {
    switch (v) {
        case PD_5V: return 5;
        case PD_9V: return 9;
        case PD_12V: return 12;
        case PD_15V: return 15;
        case PD_18V: return 18;
        case PD_20V: return 20;
        default: return 0;
    }
}

static uint16_t husb238_curr_to_ma(HUSB238_CurrentSetting c) {
    static const uint16_t k_ma[16] = {
        500, 700, 1000, 1250, 1500, 1750, 2000, 2250,
        2500, 2750, 3000, 3250, 3500, 4000, 4500, 5000
    };
    return ((unsigned)c < 16U) ? k_ma[(unsigned)c] : 0;
}

static uint8_t pd_power_with_margin(uint16_t raw_power_w) {
    // 自动降低 5W 余量，避免瞬态超功率触发适配器过流保护重启（最低保底 5W）
    uint16_t limit_w = (raw_power_w > 10U) ? (raw_power_w - 5U) : 5U;
    if (limit_w > 200U) limit_w = 200U;
    return (uint8_t)limit_w;
}

static void pd_apply_detected_contract(uint8_t volt_v, uint16_t curr_ma, bool auto_pd_power, uint16_t saved_last_pd_w) {
    uint16_t power_w = 0;
    if (volt_v >= 5 && curr_ma >= 500 && curr_ma <= 10000) {
        uint32_t w = ((uint32_t)volt_v * (uint32_t)curr_ma) / 1000U;
        if (w < 5U) w = 5U;
        if (w > 200U) w = 200U;
        power_w = (uint16_t)w;
    } else {
        volt_v = 0;
        curr_ma = 0;
    }

    if (pd_state.info_text_mutex != NULL && xSemaphoreTake(pd_state.info_text_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        pd_state.detected_volt_v = volt_v;
        pd_state.detected_curr_ma = curr_ma;
        pd_state.detected_power_w = power_w;
        xSemaphoreGive(pd_state.info_text_mutex);
    } else {
        pd_state.detected_volt_v = volt_v;
        pd_state.detected_curr_ma = curr_ma;
        pd_state.detected_power_w = power_w;
    }

    // 仅当接入了不同功率的新适配器（标称功率与上次记录不同）时，自动按 (标称功率 - 5W) 覆盖最大功率；
    // 同一适配器下允许用户手动覆盖，不反复改回。
    if (auto_pd_power && power_w >= 5 && power_w != saved_last_pd_w && power_w != pd_state.last_applied_w) {
        pd_state.last_applied_w = power_w;
        uint8_t limit_w = pd_power_with_margin(power_w);
        app_state_set_last_pd_power_w(power_w);
        app_event_t ev = {.type = APP_EVENT_SET_SUPPLY_MAX_POWER};
        ev.value.u8 = limit_w;
        (void)app_events_post(&ev, 0);
        ESP_LOGI(TAG, "Auto PD power applied: %uV %.2fA (%uW) -> limit %uW",
                 (unsigned)volt_v, (double)curr_ma / 1000.0, (unsigned)power_w, (unsigned)limit_w);
    } else if (power_w >= 5 && pd_state.last_applied_w == 0) {
        pd_state.last_applied_w = power_w;
    } else if (power_w == 0) {
        pd_state.last_applied_w = 0;
    }
}

void app_pd_init(i2c_bus_handle_t i2c_bus) {
    if (pd_state.info_text_mutex == NULL) {
        pd_state.info_text_mutex = xSemaphoreCreateMutex();
    }
    pd_state.i2c_bus = i2c_bus;

    if (i2c_bus == NULL) {
        ESP_LOGE(TAG, "app_pd_init: i2c_bus is NULL");
        pd_state.chip_type = PD_CHIP_HUSB238;
        pd_state.chip_handle = NULL;
        return;
    }

    // Prefer probing address first (no "unexpected nack" logs on missing device)
    bool has_ch32x035 = false;
    i2c_master_bus_handle_t internal_bus = i2c_bus_get_internal_bus_handle(i2c_bus);
    if (internal_bus != NULL) {
        esp_err_t probe_ret = i2c_master_probe(internal_bus, CH32X035_PD_ADDR, 50);
        has_ch32x035 = (probe_ret == ESP_OK);
    }

    if (has_ch32x035) {
        pd_state.chip_handle = ch32x035_pd_create(i2c_bus, CH32X035_PD_ADDR);
        uint8_t device_id = 0;
        esp_err_t ret = ch32x035_pd_get_device_id(pd_state.chip_handle, &device_id);
        if (ret == ESP_OK && device_id == 0x35) {
            ESP_LOGI(TAG, "CH32X035 verified with device ID: 0x%02x", device_id);
            pd_state.chip_type = PD_CHIP_CH32X035;
            return;
        }

        ESP_LOGW(TAG, "CH32X035 probe ok but device ID invalid (id=0x%02x, err=%s); using HUSB238", device_id, esp_err_to_name(ret));
        ch32x035_pd_handle_t temp_handle = pd_state.chip_handle;
        ch32x035_pd_delete(&temp_handle);
    }

    pd_state.chip_type = PD_CHIP_HUSB238;
    pd_state.chip_handle = husb238_create(i2c_bus, HUSB238_I2CADDR_DEFAULT);
}

void app_pd_update(void) {
    char tmp[sizeof(pd_state.info_text)];
    app_strbuf_t sb;
    app_strbuf_init(&sb, tmp, sizeof(tmp));

    app_state_t st = {0};
    app_state_snapshot(&st);

    // 第 1 行：Wi-Fi 状态 / IP（最优先显示）
    char wifi_str[64];
    app_wifi_get_status_str(wifi_str, sizeof(wifi_str));
    app_strbuf_appendf(&sb, "WIFI:%s\n", wifi_str);

    // 探测 PD 芯片与报文
    uint8_t det_v = 0;
    uint16_t det_ma = 0;
    const char *chip_short = "HUSB";

    if (pd_state.chip_type == PD_CHIP_HUSB238) {
        husb238_handle_t husb238 = (husb238_handle_t)pd_state.chip_handle;
        pd_state.is_attached = (husb238 != NULL) ? husb238_is_attached(husb238) : false;

        if (pd_state.is_attached) {
            pd_state.is_cc2 = husb238_get_cc_direction(husb238);
            HUSB238_VoltageSetting src_voltage = UNATTACHED;
            HUSB238_CurrentSetting src_current = CURRENT_0_5_A;
            husb238_get_pd_src_voltage(husb238, &src_voltage);
            husb238_get_pd_src_current(husb238, &src_current);
            det_v = husb238_volt_to_v(src_voltage);
            det_ma = husb238_curr_to_ma(src_current);

            HUSB238_PDSelection pd_selection_list[] = {PD_SRC_5V, PD_SRC_9V, PD_SRC_12V, PD_SRC_15V, PD_SRC_18V, PD_SRC_20V};
            pd_state.max_voltage = PD_VOLT_5V;
            uint8_t pdo_max_v = 0;
            uint16_t pdo_max_ma = 0;
            for (size_t i = 0; i < sizeof(pd_selection_list) / sizeof(pd_selection_list[0]); i++) {
                if (husb238_is_voltage_detected(husb238, pd_selection_list[i])) {
                    pd_state.max_voltage = i;
                    HUSB238_CurrentSetting currentDetected = CURRENT_0_5_A;
                    husb238_current_detected(husb238, pd_selection_list[i], &currentDetected);
                    pdo_max_v = voltage_map[i];
                    pdo_max_ma = husb238_curr_to_ma(currentDetected);
                }
            }
            if (det_v < 5 && pdo_max_v >= 5) {
                det_v = pdo_max_v;
                det_ma = pdo_max_ma;
            }
            pd_apply_detected_contract(det_v, det_ma, st.heating.auto_pd_power, st.heating.last_pd_power_w);
        } else {
            pd_apply_detected_contract(0, 0, st.heating.auto_pd_power, st.heating.last_pd_power_w);
        }
    } else {
        chip_short = "CH32";
        ch32x035_pd_handle_t ch32x035 = (ch32x035_pd_handle_t)pd_state.chip_handle;
        if (ch32x035 != NULL) {
            uint8_t reg_v = 0;
            if (ch32x035_pd_get_voltage(ch32x035, &reg_v) == ESP_OK && reg_v >= 5 && reg_v <= 48) {
                det_v = reg_v;
            } else if (st.power.voltage >= 4.5f && st.power.voltage <= 48.0f) {
                det_v = (uint8_t)lroundf(st.power.voltage);
            }
            uint16_t reg_ma = 0;
            if (ch32x035_pd_get_max_current_ma(ch32x035, &reg_ma) == ESP_OK && reg_ma >= 500 && reg_ma <= 10000) {
                det_ma = reg_ma;
            }
        }
        pd_apply_detected_contract(det_v, det_ma, st.heating.auto_pd_power, st.heating.last_pd_power_w);
    }

    // 第 2 行：PD 芯片与协商报文
    if (det_v >= 5 && det_ma >= 500) {
        unsigned pd_w = (unsigned)((uint32_t)det_v * det_ma / 1000U);
        app_strbuf_appendf(&sb, "PD:%s %uV %.1fA %uW\n", chip_short, (unsigned)det_v, (double)det_ma / 1000.0, pd_w);
    } else {
        app_strbuf_appendf(&sb, "PD:%s %.1fV\n", chip_short, (double)st.power.voltage);
    }

    // 第 3 行：最大功率限制 + 采样电阻 + 版本号
    app_strbuf_appendf(&sb, "LIM:%uW R:%umR v2.0\n",
                       (unsigned)st.heating.supply_max_power,
                       (unsigned)st.power.shunt_res);

    // 第 4 行：加热台温度 + 芯片温度
    if (isfinite(st.temp.pt1000)) {
        app_strbuf_appendf(&sb, "H:%.1f℃  C:%.1f℃\n", (double)st.temp.pt1000, (double)st.temp.chip);
    } else {
        app_strbuf_appendf(&sb, "H:---℃  C:%.1f℃\n", (double)st.temp.chip);
    }

    // 第 5 行：倾角 + I2C 在线设备
    app_strbuf_appendf(&sb, "TILT:%.0f I2C:", (double)st.lis2dh12.tilt_angle);
    if (pd_state.i2c_bus != NULL) {
        i2c_master_bus_handle_t ibus = i2c_bus_get_internal_bus_handle(pd_state.i2c_bus);
        if (ibus != NULL) {
            for (uint8_t a = 0x08; a <= 0x77; a++) {
                if (i2c_master_probe(ibus, a, 20) == ESP_OK) {
                    app_strbuf_appendf(&sb, "%02X ", a);
                }
            }
        }
    }

    if (pd_state.info_text_mutex != NULL && xSemaphoreTake(pd_state.info_text_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        strncpy(pd_state.info_text, tmp, sizeof(pd_state.info_text) - 1);
        pd_state.info_text[sizeof(pd_state.info_text) - 1] = '\0';
        xSemaphoreGive(pd_state.info_text_mutex);
    } else {
        // Best-effort update (still keep it NUL-terminated)
        strncpy(pd_state.info_text, tmp, sizeof(pd_state.info_text) - 1);
        pd_state.info_text[sizeof(pd_state.info_text) - 1] = '\0';
    }
}

bool app_pd_request_voltage(pd_voltage_t voltage) {
    if (voltage >= PD_VOLT_MAX) return false;

    if (pd_state.chip_type == PD_CHIP_HUSB238) {
        husb238_handle_t husb238 = (husb238_handle_t)pd_state.chip_handle;
        if (husb238 == NULL || !pd_state.is_attached) return false;
        HUSB238_PDSelection pd_selections[] = {PD_SRC_5V, PD_SRC_9V, PD_SRC_12V, PD_SRC_15V, PD_SRC_18V, PD_SRC_20V};
        esp_err_t ret_sel = husb238_select_pd(husb238, pd_selections[voltage]);
        esp_err_t ret_req = (ret_sel == ESP_OK) ? husb238_request_pd(husb238) : ret_sel;
        return ret_req == ESP_OK;
    } else {
        ch32x035_pd_handle_t ch32x035 = (ch32x035_pd_handle_t)pd_state.chip_handle;
        if (ch32x035 == NULL) return false;
        return ch32x035_pd_request_voltage(ch32x035, voltage_map[voltage]) == ESP_OK;
    }
}

void app_pd_request_max_voltage(void) {
    if (pd_state.chip_type == PD_CHIP_HUSB238) {
        husb238_handle_t husb238 = (husb238_handle_t)pd_state.chip_handle;
        if (husb238 == NULL || !pd_state.is_attached) return;
        HUSB238_PDSelection pd_selections[] = {PD_SRC_5V, PD_SRC_9V, PD_SRC_12V, PD_SRC_15V, PD_SRC_18V, PD_SRC_20V};

        husb238_select_pd(husb238, pd_selections[pd_state.max_voltage]);
        husb238_request_pd(husb238);
    } else {
        ch32x035_pd_handle_t ch32x035 = (ch32x035_pd_handle_t)pd_state.chip_handle;
        if (ch32x035 == NULL) return;
        // 电压映射表
        const uint8_t voltage_steps[] = {9, 12, 15, 20};

        // 遍历每个电压档位
        for (int i = 0; i < sizeof(voltage_steps) / sizeof(voltage_steps[0]); i++) {
            float target_voltage = voltage_steps[i];
            // 如果当前测量电压已经在目标电压附近或更高，跳过此档位
            app_state_t st = {0};
            app_state_snapshot(&st);
            if (st.power.voltage >= (target_voltage - 2.0f)) {
                ESP_LOGI(TAG, "Skip %dV (current: %.1fV)", voltage_steps[i], st.power.voltage);
                continue;
            }

            ESP_LOGI(TAG, "Request %dV (current: %.1fV)", voltage_steps[i], st.power.voltage);
            ch32x035_pd_request_voltage(ch32x035, voltage_steps[i]);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

bool app_pd_get_info_text_copy(char *out, size_t out_len) {
    if (out == NULL || out_len == 0) return false;

    out[0] = '\0';
    if (pd_state.info_text_mutex != NULL && xSemaphoreTake(pd_state.info_text_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        strncpy(out, pd_state.info_text, out_len - 1);
        out[out_len - 1] = '\0';
        xSemaphoreGive(pd_state.info_text_mutex);
        return true;
    }

    // Best-effort copy (still keep it NUL-terminated)
    strncpy(out, pd_state.info_text, out_len - 1);
    out[out_len - 1] = '\0';
    return true;
}

bool app_pd_get_contract(uint8_t *volt_v, uint16_t *curr_ma, uint16_t *power_w) {
    uint8_t v = 0;
    uint16_t ma = 0;
    uint16_t w = 0;
    if (pd_state.info_text_mutex != NULL && xSemaphoreTake(pd_state.info_text_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        v = pd_state.detected_volt_v;
        ma = pd_state.detected_curr_ma;
        w = pd_state.detected_power_w;
        xSemaphoreGive(pd_state.info_text_mutex);
    } else {
        v = pd_state.detected_volt_v;
        ma = pd_state.detected_curr_ma;
        w = pd_state.detected_power_w;
    }
    if (volt_v) *volt_v = v;
    if (curr_ma) *curr_ma = ma;
    if (power_w) *power_w = w;
    return (w >= 5);
}

void app_pd_reapply_auto_power(void) {
    pd_state.last_applied_w = 0;
    uint8_t v = 0;
    uint16_t ma = 0;
    uint16_t w = 0;
    if (app_pd_get_contract(&v, &ma, &w) && w >= 5) {
        pd_state.last_applied_w = w;
        app_state_set_last_pd_power_w(w);
        app_event_t ev = {.type = APP_EVENT_SET_SUPPLY_MAX_POWER};
        ev.value.u8 = pd_power_with_margin(w);
        (void)app_events_post(&ev, 0);
    }
}

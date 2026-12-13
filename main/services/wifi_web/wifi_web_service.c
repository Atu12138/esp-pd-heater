#include "wifi_web_service.h"

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_buzzer.h"
#include "app_events.h"
#include "app_services.h"
#include "app_state.h"
#include "app_ui.h"
#include "app_usb_pd.h"
#include "beep.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#define TAG "wifi_web"

#define WIFI_NVS_NAMESPACE "wifi"
#define WIFI_NVS_KEY_SSID "ssid"
#define WIFI_NVS_KEY_PASS "pass"
#define WIFI_NVS_KEY_PIN "pin"
#define WIFI_NVS_KEY_LOCK_EN "lock_en"
#define WIFI_AP_SSID "ESP-PD-Heater"
#define WIFI_AP_PASS "12345678"
#define WIFI_DEFAULT_SSID ""
#define WIFI_DEFAULT_PASS ""
#define WIFI_DEFAULT_PIN "1234"
#define WIFI_STA_MAX_RETRY 8

static SemaphoreHandle_t s_wifi_mutex = NULL;
static char s_wifi_status[64] = "INIT";
static char s_sta_ssid[33] = {0};
static char s_sta_pass[65] = {0};
static char s_lock_pin[5] = WIFI_DEFAULT_PIN;
static bool s_lock_enabled = true;
static int s_sta_retry = 0;
static int s_last_disc_reason = 0;
static volatile bool s_sta_got_ip = false;
static volatile bool s_ap_fallback_active = false;
static volatile bool s_ap_fallback_pending = false;
static bool s_scan_in_progress = false;
static httpd_handle_t s_httpd = NULL;

static void set_wifi_status(const char *status) {
    if (s_wifi_mutex) xSemaphoreTake(s_wifi_mutex, portMAX_DELAY);
    snprintf(s_wifi_status, sizeof(s_wifi_status), "%s", status ? status : "");
    if (s_wifi_mutex) xSemaphoreGive(s_wifi_mutex);
}

void app_wifi_get_status_str(char *out, size_t out_size) {
    if (out == NULL || out_size == 0) return;
    if (s_wifi_mutex) xSemaphoreTake(s_wifi_mutex, portMAX_DELAY);
    snprintf(out, out_size, "%s", s_wifi_status);
    if (s_wifi_mutex) xSemaphoreGive(s_wifi_mutex);
}

static bool is_valid_pin4(const char *pin) {
    if (!pin || strlen(pin) != 4) return false;
    for (int i = 0; i < 4; i++) {
        if (pin[i] < '0' || pin[i] > '9') return false;
    }
    return true;
}

static void web_beep_start(void) {
    app_state_t st = {0};
    app_state_snapshot(&st);
    uint8_t vol = st.config.buzzer_volume < 1 ? 1 : st.config.buzzer_volume;
    beep(st.config.buzzer_note, calculate_buzzer_volume(vol), 0.08, 0.06, 2);
}

static void start_ap_fallback_now(void) {
    if (s_ap_fallback_active) return;
    s_ap_fallback_active = true;

    (void)esp_wifi_disconnect();
    (void)esp_wifi_stop();

    wifi_config_t ap_cfg = {0};
    snprintf((char *)ap_cfg.ap.ssid, sizeof(ap_cfg.ap.ssid), "%s", WIFI_AP_SSID);
    ap_cfg.ap.ssid_len = (uint8_t)strlen(WIFI_AP_SSID);
    snprintf((char *)ap_cfg.ap.password, sizeof(ap_cfg.ap.password), "%s", WIFI_AP_PASS);
    ap_cfg.ap.channel = 6;
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap_cfg.ap.ssid_hidden = 0;
    ap_cfg.ap.beacon_interval = 100;

    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err != ESP_OK) {
        char ebuf[48];
        snprintf(ebuf, sizeof(ebuf), "AP ERR %s", esp_err_to_name(err));
        set_wifi_status(ebuf);
        return;
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_max_tx_power(40));
    if (s_last_disc_reason == WIFI_REASON_AUTH_FAIL ||
        s_last_disc_reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
        s_last_disc_reason == WIFI_REASON_HANDSHAKE_TIMEOUT ||
        s_last_disc_reason == WIFI_REASON_MIC_FAILURE) {
        set_wifi_status("AP 192.168.4.1 (PWD ERR)");
    } else {
        set_wifi_status("AP 192.168.4.1");
    }
}

static void wifi_ap_fallback_task(void *arg) {
    (void)arg;
    start_ap_fallback_now();
    vTaskDelete(NULL);
}

static void trigger_ap_fallback(void) {
    if (s_ap_fallback_active || s_ap_fallback_pending) return;
    s_ap_fallback_pending = true;
    xTaskCreate(wifi_ap_fallback_task, "wifi_ap_fb", 3072, NULL, 5, NULL);
}

static void wifi_sta_watchdog_task(void *arg) {
    (void)arg;
    // 最多等待 12 秒，未连上路由器（无论密码错误、找不到网络还是 DHCP 超时）一律自动切回 AP 模式
    for (int i = 0; i < 24; i++) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (s_sta_got_ip || s_ap_fallback_active || s_ap_fallback_pending) {
            vTaskDelete(NULL);
            return;
        }
    }
    if (!s_sta_got_ip) {
        trigger_ap_fallback();
    }
    vTaskDelete(NULL);
}

static void wifi_load_creds(void) {
    nvs_handle_t nvs = 0;
    if (nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        size_t len = sizeof(s_sta_ssid);
        if (nvs_get_str(nvs, WIFI_NVS_KEY_SSID, s_sta_ssid, &len) != ESP_OK) {
            s_sta_ssid[0] = '\0';
        }
        len = sizeof(s_sta_pass);
        if (nvs_get_str(nvs, WIFI_NVS_KEY_PASS, s_sta_pass, &len) != ESP_OK) {
            s_sta_pass[0] = '\0';
        }
        char pin_buf[8] = {0};
        len = sizeof(pin_buf);
        if (nvs_get_str(nvs, WIFI_NVS_KEY_PIN, pin_buf, &len) == ESP_OK && is_valid_pin4(pin_buf)) {
            memcpy(s_lock_pin, pin_buf, 5);
        }
        uint8_t lock_en = 1;
        if (nvs_get_u8(nvs, WIFI_NVS_KEY_LOCK_EN, &lock_en) == ESP_OK) {
            s_lock_enabled = (lock_en != 0);
        }
        nvs_close(nvs);
    }

    if (s_sta_ssid[0] == '\0' && WIFI_DEFAULT_SSID[0] != '\0') {
        snprintf(s_sta_ssid, sizeof(s_sta_ssid), "%s", WIFI_DEFAULT_SSID);
        snprintf(s_sta_pass, sizeof(s_sta_pass), "%s", WIFI_DEFAULT_PASS);
    }
}

static esp_err_t wifi_save_creds(const char *ssid, const char *pass) {
    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;

    err = nvs_set_str(nvs, WIFI_NVS_KEY_SSID, ssid ? ssid : "");
    if (err == ESP_OK) {
        err = nvs_set_str(nvs, WIFI_NVS_KEY_PASS, pass ? pass : "");
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);
    return err;
}

static esp_err_t wifi_save_lock(bool enabled, const char *new_pin) {
    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;

    err = nvs_set_u8(nvs, WIFI_NVS_KEY_LOCK_EN, enabled ? 1 : 0);
    if (err == ESP_OK && new_pin && is_valid_pin4(new_pin)) {
        err = nvs_set_str(nvs, WIFI_NVS_KEY_PIN, new_pin);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);

    if (err == ESP_OK) {
        if (s_wifi_mutex) xSemaphoreTake(s_wifi_mutex, portMAX_DELAY);
        s_lock_enabled = enabled;
        if (new_pin && is_valid_pin4(new_pin)) {
            memcpy(s_lock_pin, new_pin, 5);
        }
        if (s_wifi_mutex) xSemaphoreGive(s_wifi_mutex);
    }
    return err;
}

static void delayed_restart_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        if (!s_ap_fallback_active && !s_ap_fallback_pending && s_sta_ssid[0] != '\0') {
            set_wifi_status("STA...");
            esp_wifi_connect();
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *dis = (wifi_event_sta_disconnected_t *)event_data;
        const int reason = dis ? (int)dis->reason : 0;
        s_last_disc_reason = reason;
        s_sta_got_ip = false;
        if (!s_ap_fallback_active && !s_ap_fallback_pending && !s_scan_in_progress) {
            const bool auth_err = (reason == WIFI_REASON_AUTH_FAIL ||
                                   reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
                                   reason == WIFI_REASON_HANDSHAKE_TIMEOUT ||
                                   reason == WIFI_REASON_MIC_FAILURE);
            const int max_retry = auth_err ? 3 : WIFI_STA_MAX_RETRY;
            if (s_sta_retry < max_retry) {
                s_sta_retry++;
                char rbuf[48];
                snprintf(rbuf, sizeof(rbuf), "STA R:%d %d/%d", reason, s_sta_retry, max_retry);
                set_wifi_status(rbuf);
                esp_wifi_connect();
            } else {
                trigger_ap_fallback();
            }
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        s_sta_got_ip = true;
        s_sta_retry = 0;
        s_last_disc_reason = 0;
        char buf[48];
        snprintf(buf, sizeof(buf), IPSTR, IP2STR(&event->ip_info.ip));
        set_wifi_status(buf);
    }
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(char *dst, size_t dst_size, const char *src) {
    if (!dst || dst_size == 0) return;
    size_t j = 0;
    for (size_t i = 0; src && src[i] != '\0' && j + 1 < dst_size; i++) {
        if (src[i] == '+') {
            dst[j++] = ' ';
        } else if (src[i] == '%' && src[i + 1] && src[i + 2]) {
            int hi = hex_val(src[i + 1]);
            int lo = hex_val(src[i + 2]);
            if (hi >= 0 && lo >= 0) {
                dst[j++] = (char)((hi << 4) | lo);
                i += 2;
            } else {
                dst[j++] = src[i];
            }
        } else {
            dst[j++] = src[i];
        }
    }
    dst[j] = '\0';
}

static bool get_query_param(httpd_req_t *req, const char *key, char *out, size_t out_size) {
    size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen == 0 || qlen > 255) return false;
    char qbuf[256];
    if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) != ESP_OK) return false;
    char raw[128];
    if (httpd_query_key_value(qbuf, key, raw, sizeof(raw)) != ESP_OK) return false;
    url_decode(out, out_size, raw);
    return true;
}

static bool check_pin_auth(httpd_req_t *req) {
    bool enabled = true;
    char cur_pin[5] = {0};
    if (s_wifi_mutex) xSemaphoreTake(s_wifi_mutex, portMAX_DELAY);
    enabled = s_lock_enabled;
    memcpy(cur_pin, s_lock_pin, 5);
    if (s_wifi_mutex) xSemaphoreGive(s_wifi_mutex);

    if (!enabled) return true;

    char supplied[16] = {0};
    bool has_pin = (httpd_req_get_hdr_value_str(req, "X-Pin", supplied, sizeof(supplied)) == ESP_OK);
    if (!has_pin) {
        has_pin = get_query_param(req, "pin", supplied, sizeof(supplied));
    }
    if (has_pin && strcmp(supplied, cur_pin) == 0) {
        return true;
    }

    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "页面已锁定，请先输入4位密码");
    return false;
}

static const char INDEX_HTML[] =
    "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>ESP-PD-Heater</title><style>"
    "body{margin:0;padding:12px;background:#111;color:#eee;font-family:system-ui,sans-serif;max-width:520px;margin:auto}"
    ".card{background:#1c1c1c;border:1px solid #2e2e2e;border-radius:10px;padding:12px;margin-bottom:12px}"
    "h2{margin:0 0 10px;font-size:16px;color:#88c0d0;display:flex;justify-content:space-between;align-items:center}"
    ".big{font-size:34px;font-weight:700;display:flex;align-items:center;justify-content:space-between;gap:8px}"
    ".badge{font-size:13px;padding:4px 10px;border-radius:99px;background:#333;color:#bbb;white-space:nowrap}"
    ".badge.on{background:#145a4f;color:#1ad1b2}"
    ".grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}"
    ".stat{background:#252525;border-radius:8px;padding:8px;text-align:center;font-size:13px}"
    ".stat b{display:block;font-size:16px;margin-top:2px;color:#fff}"
    "button{border:0;border-radius:8px;padding:9px 12px;font-size:14px;font-weight:600;cursor:pointer;color:#fff;background:#2b5b6c;white-space:nowrap;flex-shrink:0}"
    "button:active{opacity:.8}.btn-on{background:#148f77}.btn-off{background:#b03a2e}.btn-m{background:#252525;border:1px solid #444}"
    ".btn-m.act{background:#145a4f;border-color:#1ad1b2}.btn-lk{background:#333;padding:5px 10px;font-size:12px}"
    ".row{display:flex;gap:8px;align-items:center;margin-top:8px}"
    "input{background:#252525;border:1px solid #444;color:#fff;border-radius:6px;padding:7px;width:100%;min-width:0;box-sizing:border-box}"
    "label{font-size:13px;color:#aaa;white-space:nowrap}.msg{font-size:13px;color:#1ad1b2;margin-top:6px;min-height:18px}"
    "#lock_ov{position:fixed;inset:0;background:rgba(10,12,14,.94);backdrop-filter:blur(8px);z-index:999;display:none;flex-direction:column;align-items:center;justify-content:center;padding:20px}"
    ".lk-box{background:#1c1c1c;border:1px solid #333;border-radius:16px;padding:22px;width:100%;max-width:300px;text-align:center}"
    ".dots{display:flex;justify-content:center;gap:14px;margin:16px 0}"
    ".dot{width:16px;height:16px;border-radius:50%;border:2px solid #555;transition:.15s}"
    ".dot.f{background:#1ad1b2;border-color:#1ad1b2}"
    ".pad{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin-top:10px}"
    ".pad button{padding:14px;font-size:20px;background:#2a2a2a;border-radius:10px}"
    ".pad button.fn{font-size:14px;background:#333;color:#bbb}"
    ".pg-item{display:flex;align-items:center;gap:6px;background:#252525;border:1px solid #333;border-radius:8px;padding:6px 8px;margin-top:6px}"
    ".pg-item input[type=checkbox]{width:18px;height:18px;margin:0;accent-color:#1ad1b2;flex-shrink:0}"
    ".pg-name{flex:1;font-size:13px;color:#eee}.pg-btn{padding:4px 8px;font-size:12px;background:#333}"
    ".pg-btn.hm{background:#148f77;color:#fff}"
    ".wf-list{max-height:170px;overflow-y:auto;margin-top:6px;display:flex;flex-direction:column;gap:5px}"
    ".wf-item{display:flex;justify-content:space-between;align-items:center;background:#252525;border:1px solid #383838;border-radius:7px;padding:7px 10px;cursor:pointer;font-size:13px}"
    ".wf-item:active{background:#145a4f;border-color:#1ad1b2}"
    "</style></head><body>"
    "<div id='lock_ov'><div class='lk-box'><div style='font-size:18px;font-weight:700;color:#88c0d0'>🔒 页面已锁定</div>"
    "<div style='font-size:12px;color:#888;margin-top:4px'>请输入 4 位数字密码（默认 1234）</div>"
    "<div class='dots'><span class='dot' id='d0'></span><span class='dot' id='d1'></span><span class='dot' id='d2'></span><span class='dot' id='d3'></span></div>"
    "<div id='lk_err' style='font-size:13px;color:#e74c3c;min-height:18px;margin-bottom:6px'></div>"
    "<div class='pad'>"
    "<button onclick='pk(1)'>1</button><button onclick='pk(2)'>2</button><button onclick='pk(3)'>3</button>"
    "<button onclick='pk(4)'>4</button><button onclick='pk(5)'>5</button><button onclick='pk(6)'>6</button>"
    "<button onclick='pk(7)'>7</button><button onclick='pk(8)'>8</button><button onclick='pk(9)'>9</button>"
    "<button class='fn' onclick='pclr()'>清空</button><button onclick='pk(0)'>0</button><button class='fn' onclick='pdel()'>⌫</button>"
    "</div></div></div>"
    "<div class='card'><div class='big'><span><span id='t'>--</span>℃ <small style='font-size:15px;color:#888'>/ <span id='tg'>--</span>℃</small></span>"
    "<span style='display:flex;align-items:center;gap:6px'><span id='st' class='badge'>空闲</span><button id='btn_lk' class='btn-lk' style='display:none' onclick='lockNow()'>🔒 锁定</button></span></div>"
    "<div class='grid'><div class='stat'>电压<b id='v'>--</b></div><div class='stat'>电流<b id='c'>--</b></div><div class='stat'>功率<b id='p'>--</b></div></div>"
    "<div class='row'><button class='btn-on' style='flex:1' onclick='setHeat(1)'>开启加热</button>"
    "<button class='btn-off' style='flex:1' onclick='setHeat(0)'>停止加热</button></div></div>"
    "<div class='card'><h2>记忆温度槽（点击启停 / 切换）</h2><div class='grid'>"
    "<button id='m0' class='btn-m' onclick='applyM(0)'>M1<br>--℃</button>"
    "<button id='m1' class='btn-m' onclick='applyM(1)'>M2<br>--℃</button>"
    "<button id='m2' class='btn-m' onclick='applyM(2)'>M3<br>--℃</button></div>"
    "<div class='row'><input id='i0' type='number' min='0' max='300' placeholder='M1'>"
    "<input id='i1' type='number' min='0' max='300' placeholder='M2'>"
    "<input id='i2' type='number' min='0' max='300' placeholder='M3'>"
    "<button onclick='saveM()'>保存</button></div></div>"
    "<div class='card'><h2>常用参数与定时关停</h2>"
    "<div class='row' style='margin-top:0;justify-content:space-between'><span id='pd_info' style='font-size:13px;color:#88c0d0'>PD 报文: 识别中...</span>"
    "<button id='btn_apd' class='btn-lk' onclick='toggleAutoPd()'>自动设功率: --</button></div>"
    "<div class='row'><label>目标温度</label><input id='cfg_t' type='number' min='0' max='300'><label>最大功率W</label><input id='cfg_p' type='number' min='5' max='200'></div>"
    "<div class='row'><label>采样电阻mR</label><input id='cfg_r' type='number' min='1' max='20'><label>定时关停(分)</label><input id='cfg_tm' type='number' min='0' max='180' placeholder='0=关闭'></div>"
    "<div class='row'><label>屏幕待机(秒)</label><input id='cfg_slp' type='number' min='0' max='3600' placeholder='0=常亮'><button onclick='saveCfg()'>保存参数</button></div>"
    "<div class='row'><span style='font-size:12px;color:#888;flex:1'>定时 0=不限时(到时响5声)；待机 0=常亮(加热时禁止息屏，按滚轮唤醒)</span></div>"
    "<div class='row'><label>KP</label><input id='cfg_kp' type='number'><label>KI</label><input id='cfg_ki' type='number' step='0.01'><label>KD</label><input id='cfg_kd' type='number'><button onclick='savePid()'>保存PID</button></div></div>"
    "<div class='card'><h2>机身滚轮页面管理</h2><div style='font-size:12px;color:#888;margin-bottom:4px'>勾选要显示的页面，可用 ↑/↓ 调整顺序，并指定开机主页（实时生效）</div>"
    "<div id='pg_list'></div>"
    "<div class='row'><button style='flex:1' onclick='savePages()'>保存页面布局</button><button class='btn-lk' style='padding:9px 12px;font-size:14px' onclick='resetPages()'>恢复默认</button></div></div>"
    "<div class='card'><h2>页面锁（4位数字密码）<span id='lk_st' style='font-size:12px;color:#aaa'>--</span></h2>"
    "<div class='row'><input id='new_pin' type='password' inputmode='numeric' maxlength='4' placeholder='新 4 位数字密码（留空则不改）'>"
    "<button onclick='saveLock(1)'>启用/改密</button><button class='btn-off' onclick='saveLock(0)'>关闭锁</button></div></div>"
    "<div class='card'><h2>Wi-Fi 配网（2.4GHz）<button id='btn_scan' class='btn-lk' onclick='scanWifi()'>🔍 扫描附近 Wi-Fi</button></h2>"
    "<div style='font-size:12px;color:#888;margin-bottom:6px'>当前: <span id='wf'>--</span>（密码错误将自动退回 AP 热点 192.168.4.1）</div>"
    "<div id='wf_list' class='wf-list'></div>"
    "<div class='row'><input id='ssid' placeholder='点击上方搜索结果或手动输入 Wi-Fi 名称'><input id='pass' type='password' placeholder='Wi-Fi 密码'></div>"
    "<div class='row'><button style='width:100%' onclick='saveWifi()'>保存 Wi-Fi 并重启连接</button></div></div>"
    "<div class='card'><h2>无线 OTA 升级</h2>"
    "<div class='row'><input id='ota_f' type='file' accept='.bin'><button onclick='doOta()'>上传升级</button></div>"
    "<div id='ota_m' class='msg'></div></div>"
    "<script>let init=false,pinBuf='',curPin=sessionStorage.getItem('esp_pin')||'',lockEn=true,unlocked=false,autoPd=true;"
    "const PG_NAMES=['实时曲线','回流焊','简洁面板','大数字主界面','记忆温度槽 M1-M3','温度与 PID','功率与校准','电源保护','系统设置','系统信息 (Info)'];"
    "let pgMask=1023,pgHome=3,pgOrd=[0,1,2,3,4,5,6,7,8,9];"
    "function renderPages(){let h='';for(let i=0;i<pgOrd.length;i++){let id=pgOrd[i];let chk=(pgMask&(1<<id))?'checked':'';let isH=(pgHome===id);"
    "h+=\"<div class='pg-item'><input type='checkbox' \"+chk+\" onchange='togPg(\"+id+\",this.checked)'><span class='pg-name'>\"+PG_NAMES[id]+\"</span>\""
    "+\"<button class='pg-btn' onclick='mvPg(\"+i+\",-1)'>↑</button><button class='pg-btn' onclick='mvPg(\"+i+\",1)'>↓</button>\""
    "+\"<button class='pg-btn\"+(isH?' hm':'')+\"' onclick='setHm(\"+id+\")'>\"+(isH?'当前主页':'设为主页')+\"</button></div>\";}"
    "document.getElementById('pg_list').innerHTML=h;}"
    "function togPg(id,on){if(on)pgMask|=(1<<id);else{let m=pgMask&~(1<<id);if(m===0){alert('至少保留 1 个显示页面');renderPages();return;}pgMask=m;if(pgHome===id){for(let x of pgOrd)if(pgMask&(1<<x)){pgHome=x;break;}}}renderPages();}"
    "function mvPg(i,d){let j=i+d;if(j<0||j>=pgOrd.length)return;let t=pgOrd[i];pgOrd[i]=pgOrd[j];pgOrd[j]=t;renderPages();}"
    "function setHm(id){pgMask|=(1<<id);pgHome=id;renderPages();}"
    "async function savePages(){if(await post('/api/ui/pages?mask='+pgMask+'&home='+pgHome+'&order='+pgOrd.join(',')))alert('页面布局已保存并生效');}"
    "async function resetPages(){pgMask=1023;pgHome=3;pgOrd=[0,1,2,3,4,5,6,7,8,9];renderPages();await savePages();}"
    "function fmtT(s){let m=Math.floor(s/60),r=s%60;return (m<10?'0':'')+m+':'+(r<10?'0':'')+r;}"
    "function drawDots(){for(let i=0;i<4;i++)document.getElementById('d'+i).className='dot'+(i<pinBuf.length?' f':'');}"
    "function showLock(show){document.getElementById('lock_ov').style.display=show?'flex':'none';if(show){pinBuf='';drawDots();}}"
    "function lockNow(){sessionStorage.removeItem('esp_pin');curPin='';unlocked=false;showLock(true);}"
    "function pclr(){pinBuf='';document.getElementById('lk_err').innerText='';drawDots();}"
    "function pdel(){pinBuf=pinBuf.slice(0,-1);drawDots();}"
    "async function pk(n){if(pinBuf.length>=4)return;pinBuf+=String(n);document.getElementById('lk_err').innerText='';drawDots();"
    "if(pinBuf.length===4){let r=await fetch('/api/unlock?pin='+pinBuf,{method:'POST'});"
    "if(r.ok){curPin=pinBuf;sessionStorage.setItem('esp_pin',curPin);unlocked=true;showLock(false);}else{document.getElementById('lk_err').innerText='密码错误，请重试';pinBuf='';drawDots();}}}"
    "document.addEventListener('keydown',e=>{if(document.getElementById('lock_ov').style.display==='flex'){if(e.key>='0'&&e.key<='9')pk(e.key);else if(e.key==='Backspace')pdel();}});"
    "async function verifyStored(){if(!curPin){showLock(true);return;}let r=await fetch('/api/unlock?pin='+curPin,{method:'POST'});if(r.ok){unlocked=true;showLock(false);}else{lockNow();}}"
    "async function refresh(){try{let r=await fetch('/api/status');let d=await r.json();"
    "lockEn=!!d.lock_en;document.getElementById('btn_lk').style.display=lockEn?'inline-block':'none';"
    "document.getElementById('lk_st').innerText=lockEn?'已开启':'已关闭';"
    "if(lockEn&&!unlocked&&document.getElementById('lock_ov').style.display!=='flex')verifyStored();"
    "if(!lockEn)showLock(false);"
    "document.getElementById('t').innerText=d.temp!==null?d.temp.toFixed(1):'---';"
    "document.getElementById('tg').innerText=d.target;"
    "let st=document.getElementById('st');let txt=d.heating?'加热中':'空闲';"
    "if(d.heating&&d.auto_off_min>0)txt+=' · '+fmtT(d.remain_sec);"
    "st.innerText=txt;st.className='badge'+(d.heating?' on':'');"
    "document.getElementById('v').innerText=d.volt.toFixed(1)+'V';"
    "document.getElementById('c').innerText=d.curr.toFixed(2)+'A';"
    "document.getElementById('p').innerText=d.power.toFixed(1)+'W';"
    "document.getElementById('wf').innerText=d.wifi+(d.ssid?' ('+d.ssid+')':'');"
    "autoPd=!!d.auto_pd;"
    "let pdLim=d.pd_w>10?(d.pd_w-5):5;"
    "document.getElementById('pd_info').innerText=d.pd_w>=5?('PD 报文: '+d.pd_v+'V '+(d.pd_ma/1000).toFixed(2)+'A ('+d.pd_w+'W'+(autoPd?' → 自动限 '+pdLim+'W':'')+')'):'PD 报文: 未识别';"
    "let ba=document.getElementById('btn_apd');ba.innerText='自动设功率: '+(autoPd?'开':'关');ba.style.background=autoPd?'#148f77':'#444';"
    "if(autoPd&&document.activeElement!==document.getElementById('cfg_p'))document.getElementById('cfg_p').value=d.max_power;"
    "for(let i=0;i<3;i++){let b=document.getElementById('m'+i);b.innerHTML='M'+(i+1)+'<br>'+d.presets[i]+'℃';"
    "b.className='btn-m'+(d.heating&&d.target===d.presets[i]?' act':'');}"
    "if(!init){init=true;for(let i=0;i<3;i++)document.getElementById('i'+i).value=d.presets[i];"
    "document.getElementById('cfg_t').value=d.target;document.getElementById('cfg_p').value=d.max_power;"
    "document.getElementById('cfg_r').value=d.shunt_res;document.getElementById('cfg_tm').value=d.auto_off_min;document.getElementById('cfg_slp').value=d.screen_sleep_s;"
    "pgMask=d.page_mask;pgHome=d.home_page;if(Array.isArray(d.page_order)&&d.page_order.length===10)pgOrd=d.page_order.slice();renderPages();"
    "document.getElementById('cfg_kp').value=d.kp;document.getElementById('cfg_ki').value=d.ki.toFixed(3);document.getElementById('cfg_kd').value=d.kd;"
    "document.getElementById('ssid').value=d.ssid||'';}}catch(e){}}"
    "async function post(u){let r=await fetch(u,{method:'POST',headers:{'X-Pin':curPin}});let t=await r.text();"
    "if(r.status===401){lockNow();return false;}if(!r.ok){alert(t);return false;}refresh();return true;}"
    "function setHeat(v){post('/api/heat?on='+v);}"
    "function toggleAutoPd(){post('/api/config?auto_pd='+(autoPd?0:1));}"
    "function applyM(i){post('/api/preset/apply?idx='+i);}"
    "async function saveM(){for(let i=0;i<3;i++){let v=document.getElementById('i'+i).value;if(v!=='')if(!await post('/api/preset/set?idx='+i+'&temp='+v))return;}alert('记忆槽已保存');}"
    "async function saveCfg(){let t=document.getElementById('cfg_t').value,p=document.getElementById('cfg_p').value,r=document.getElementById('cfg_r').value,tm=document.getElementById('cfg_tm').value,slp=document.getElementById('cfg_slp').value;"
    "if(await post('/api/config?target='+t+'&max_power='+p+'&shunt_res='+r+'&auto_off_min='+tm+'&screen_sleep_s='+slp))alert('参数已保存');}"
    "async function savePid(){let kp=document.getElementById('cfg_kp').value,ki=document.getElementById('cfg_ki').value,kd=document.getElementById('cfg_kd').value;"
    "if(await post('/api/config?kp='+kp+'&ki='+ki+'&kd='+kd))alert('PID 已保存');}"
    "async function saveLock(en){let np=document.getElementById('new_pin').value.trim();"
    "if(np!==''&&!/^\\d{4}$/.test(np)){alert('密码必须是 4 位数字');return;}"
    "let u='/api/lock/set?enabled='+en+(np?'&new_pin='+np:'');"
    "if(await post(u)){if(np){curPin=np;sessionStorage.setItem('esp_pin',curPin);document.getElementById('new_pin').value='';}"
    "alert(en?(np?'页面锁已启用并更新密码':'页面锁已启用'):'页面锁已关闭');}}"
    "async function scanWifi(){let b=document.getElementById('btn_scan'),l=document.getElementById('wf_list');"
    "b.disabled=true;b.innerText='扫描中...';l.innerHTML='<div style=\"font-size:12px;color:#888\">正在扫描附近 2.4GHz Wi-Fi...</div>';"
    "try{let r=await fetch('/api/wifi/scan');let a=await r.json();if(!a.length){l.innerHTML='<div style=\"font-size:12px;color:#888\">未发现附近 2.4GHz Wi-Fi</div>';}"
    "else{l.innerHTML='';a.forEach(x=>{let d=document.createElement('div');d.className='wf-item';"
    "d.innerHTML='<span>'+(x.auth?'🔒 ':'')+'</span><span style=\"color:#88c0d0;font-size:12px\">'+x.rssi+'dBm</span>';"
    "d.firstChild.appendChild(document.createTextNode(x.ssid));"
    "d.onclick=()=>{document.getElementById('ssid').value=x.ssid;document.getElementById('pass').focus();};l.appendChild(d);});}}"
    "catch(e){l.innerHTML='<div style=\"font-size:12px;color:#e74c3c\">扫描失败，请重试</div>';}"
    "b.disabled=false;b.innerText='🔍 扫描附近 Wi-Fi';}"
    "async function saveWifi(){let s=encodeURIComponent(document.getElementById('ssid').value),p=encodeURIComponent(document.getElementById('pass').value);"
    "if(!s){alert('请输入 Wi-Fi 名称');return;}if(await post('/api/wifi?ssid='+s+'&pass='+p))alert('已保存，设备正在重启连接...');}"
    "function doOta(){let f=document.getElementById('ota_f').files[0];if(!f){alert('请先选择 .bin 固件文件');return;}"
    "let m=document.getElementById('ota_m');let xhr=new XMLHttpRequest();xhr.open('POST','/api/ota',true);xhr.setRequestHeader('X-Pin',curPin);"
    "xhr.upload.onprogress=e=>{if(e.lengthComputable)m.innerText='上传中 '+Math.round(e.loaded*100/e.total)+'%';};"
    "xhr.onload=()=>{if(xhr.status===401)lockNow();m.innerText=xhr.responseText;};xhr.onerror=()=>{m.innerText='上传失败';};xhr.send(f);}"
    "refresh();setInterval(refresh,1000);</script></body></html>";

static esp_err_t index_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t pd_info_get_handler(httpd_req_t *req) {
    char info[512] = {0};
    app_pd_get_info_text_copy(info, sizeof(info));
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, info);
}

static esp_err_t status_get_handler(httpd_req_t *req) {
    app_state_t st = {0};
    app_state_snapshot(&st);

    char wf[64];
    app_wifi_get_status_str(wf, sizeof(wf));

    bool lock_en = true;
    if (s_wifi_mutex) xSemaphoreTake(s_wifi_mutex, portMAX_DELAY);
    lock_en = s_lock_enabled;
    if (s_wifi_mutex) xSemaphoreGive(s_wifi_mutex);

    uint32_t remain_sec = 0;
    if (st.heating.on && st.heating.auto_off_min > 0 && st.heating.start_time > 0) {
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        const uint32_t elapsed_ms = now_ms - st.heating.start_time;
        const uint32_t limit_ms = (uint32_t)st.heating.auto_off_min * 60000U;
        if (limit_ms > elapsed_ms) {
            remain_sec = (limit_ms - elapsed_ms + 999U) / 1000U;
        }
    }

    char temp_str[16];
    if (isfinite(st.temp.pt1000)) {
        snprintf(temp_str, sizeof(temp_str), "%.1f", (double)st.temp.pt1000);
    } else {
        snprintf(temp_str, sizeof(temp_str), "null");
    }

    uint8_t pd_v = 0;
    uint16_t pd_ma = 0;
    uint16_t pd_w = 0;
    (void)app_pd_get_contract(&pd_v, &pd_ma, &pd_w);

    char ord_str[48];
    snprintf(ord_str, sizeof(ord_str), "[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]",
             (unsigned)st.config.ui_page_order[0], (unsigned)st.config.ui_page_order[1],
             (unsigned)st.config.ui_page_order[2], (unsigned)st.config.ui_page_order[3],
             (unsigned)st.config.ui_page_order[4], (unsigned)st.config.ui_page_order[5],
             (unsigned)st.config.ui_page_order[6], (unsigned)st.config.ui_page_order[7],
             (unsigned)st.config.ui_page_order[8], (unsigned)st.config.ui_page_order[9]);

    char json[640];
    snprintf(json,
             sizeof(json),
             "{\"temp\":%s,\"target\":%u,\"heating\":%s,\"volt\":%.2f,\"curr\":%.2f,\"power\":%.1f,"
             "\"presets\":[%u,%u,%u],\"max_power\":%u,\"shunt_res\":%u,\"auto_off_min\":%u,\"remain_sec\":%u,"
             "\"screen_sleep_s\":%u,\"screen_asleep\":%s,\"page_mask\":%u,\"home_page\":%u,\"page_order\":%s,"
             "\"pd_v\":%u,\"pd_ma\":%u,\"pd_w\":%u,\"auto_pd\":%s,"
             "\"kp\":%.0f,\"ki\":%.3f,\"kd\":%.0f,\"lock_en\":%s,\"wifi\":\"%s\",\"ssid\":\"%s\"}",
             temp_str,
             (unsigned)st.temp.pid_target,
             st.heating.on ? "true" : "false",
             (double)st.power.voltage,
             (double)st.power.current,
             (double)st.power.power,
             (unsigned)st.temp.presets[0],
             (unsigned)st.temp.presets[1],
             (unsigned)st.temp.presets[2],
             (unsigned)st.heating.supply_max_power,
             (unsigned)st.power.shunt_res,
             (unsigned)st.heating.auto_off_min,
             (unsigned)remain_sec,
             (unsigned)st.config.screen_sleep_s,
             app_screen_is_asleep() ? "true" : "false",
             (unsigned)st.config.ui_page_mask,
             (unsigned)st.config.ui_home_page,
             ord_str,
             (unsigned)pd_v,
             (unsigned)pd_ma,
             (unsigned)pd_w,
             st.heating.auto_pd_power ? "true" : "false",
             (double)st.temp.pid.kp,
             (double)st.temp.pid.ki,
             (double)st.temp.pid.kd,
             lock_en ? "true" : "false",
             wf,
             s_sta_ssid);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t unlock_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t lock_set_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char s_en[8] = {0};
    char s_np[16] = {0};
    if (!get_query_param(req, "enabled", s_en, sizeof(s_en))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing enabled");
        return ESP_OK;
    }
    bool en = (atoi(s_en) != 0);
    bool has_np = get_query_param(req, "new_pin", s_np, sizeof(s_np)) && s_np[0] != '\0';
    if (has_np && !is_valid_pin4(s_np)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "PIN must be 4 digits");
        return ESP_OK;
    }
    if (wifi_save_lock(en, has_np ? s_np : NULL) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "nvs save failed");
        return ESP_OK;
    }
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t heat_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char val[16];
    if (!get_query_param(req, "on", val, sizeof(val))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing on");
        return ESP_OK;
    }
    bool on = (atoi(val) != 0);
    if (on) {
        app_state_t st = {0};
        app_state_snapshot(&st);
        if (st.power.voltage < (float)st.power.min_voltage) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Undervoltage: heating blocked");
            return ESP_OK;
        }
    }
    app_event_t ev = {.type = APP_EVENT_SET_HEATING};
    ev.value.b = on;
    (void)app_events_post(&ev, 0);
    if (on) {
        web_beep_start();
    }
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t preset_apply_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char val[16];
    if (!get_query_param(req, "idx", val, sizeof(val))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing idx");
        return ESP_OK;
    }
    int idx = atoi(val);
    if (idx < 0 || idx >= APP_TEMP_PRESET_COUNT) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid idx");
        return ESP_OK;
    }

    app_state_t st = {0};
    app_state_snapshot(&st);

    if (st.heating.on && st.temp.pid_target == st.temp.presets[idx]) {
        app_event_t ev_h = {.type = APP_EVENT_SET_HEATING};
        ev_h.value.b = false;
        (void)app_events_post(&ev_h, 0);
        return httpd_resp_sendstr(req, "OK");
    }

    app_event_t ev_t = {.type = APP_EVENT_SET_PID_TARGET};
    ev_t.value.u16 = st.temp.presets[idx];
    (void)app_events_post(&ev_t, 0);

    if (st.power.voltage < (float)st.power.min_voltage) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Target switched, but undervoltage blocked heating");
        return ESP_OK;
    }

    app_event_t ev_h = {.type = APP_EVENT_SET_HEATING};
    ev_h.value.b = true;
    (void)app_events_post(&ev_h, 0);
    web_beep_start();
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t preset_set_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char s_idx[16], s_temp[16];
    if (!get_query_param(req, "idx", s_idx, sizeof(s_idx)) || !get_query_param(req, "temp", s_temp, sizeof(s_temp))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing params");
        return ESP_OK;
    }
    int idx = atoi(s_idx);
    int temp = atoi(s_temp);
    if (idx < 0 || idx >= APP_TEMP_PRESET_COUNT || temp < APP_TEMP_PRESET_MIN_C || temp > APP_TEMP_PRESET_MAX_C) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "out of range");
        return ESP_OK;
    }
    app_event_t ev = {.type = APP_EVENT_SET_TEMP_PRESET};
    ev.value.temp_preset.idx = (uint8_t)idx;
    ev.value.temp_preset.temp_c = (uint16_t)temp;
    (void)app_events_post(&ev, 0);
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t config_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char val[24];
    if (get_query_param(req, "target", val, sizeof(val))) {
        int v = atoi(val);
        if (v >= 0 && v <= 300) {
            app_event_t ev = {.type = APP_EVENT_SET_PID_TARGET};
            ev.value.u16 = (uint16_t)v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "max_power", val, sizeof(val))) {
        int v = atoi(val);
        if (v >= 5 && v <= 200) {
            app_event_t ev = {.type = APP_EVENT_SET_SUPPLY_MAX_POWER};
            ev.value.u8 = (uint8_t)v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "shunt_res", val, sizeof(val))) {
        int v = atoi(val);
        if (v >= 1 && v <= 20) {
            app_event_t ev = {.type = APP_EVENT_SET_SHUNT_RES};
            ev.value.u8 = (uint8_t)v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "auto_off_min", val, sizeof(val))) {
        int v = atoi(val);
        if (v >= 0 && v <= APP_AUTO_OFF_MAX_MIN) {
            app_event_t ev = {.type = APP_EVENT_SET_AUTO_OFF_MIN};
            ev.value.u16 = (uint16_t)v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "auto_pd", val, sizeof(val))) {
        bool en = (atoi(val) != 0);
        app_event_t ev = {.type = APP_EVENT_SET_AUTO_PD_POWER};
        ev.value.b = en;
        (void)app_events_post(&ev, 0);
        if (en) {
            app_pd_reapply_auto_power();
        }
    }
    if (get_query_param(req, "screen_sleep_s", val, sizeof(val))) {
        int v = atoi(val);
        if (v >= 0 && v <= APP_SCREEN_SLEEP_MAX_S) {
            app_event_t ev = {.type = APP_EVENT_SET_SCREEN_SLEEP_S};
            ev.value.u16 = (uint16_t)v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "kp", val, sizeof(val))) {
        float v = strtof(val, NULL);
        if (v >= 0.0f && v <= 300.0f) {
            app_event_t ev = {.type = APP_EVENT_SET_PID_KP};
            ev.value.f = v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "ki", val, sizeof(val))) {
        float v = strtof(val, NULL);
        if (v >= 0.0f && v <= 10.0f) {
            app_event_t ev = {.type = APP_EVENT_SET_PID_KI};
            ev.value.f = v;
            (void)app_events_post(&ev, 0);
        }
    }
    if (get_query_param(req, "kd", val, sizeof(val))) {
        float v = strtof(val, NULL);
        if (v >= 0.0f && v <= 300.0f) {
            app_event_t ev = {.type = APP_EVENT_SET_PID_KD};
            ev.value.f = v;
            (void)app_events_post(&ev, 0);
        }
    }
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t ui_pages_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char s_mask[16] = {0}, s_home[16] = {0}, s_ord[64] = {0};
    if (!get_query_param(req, "mask", s_mask, sizeof(s_mask)) ||
        !get_query_param(req, "home", s_home, sizeof(s_home)) ||
        !get_query_param(req, "order", s_ord, sizeof(s_ord))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing params");
        return ESP_OK;
    }

    uint16_t mask = (uint16_t)atoi(s_mask);
    uint8_t home = (uint8_t)atoi(s_home);
    uint8_t order[APP_UI_PAGE_COUNT] = {0};
    int count = 0;
    char *p = s_ord;
    while (*p && count < APP_UI_PAGE_COUNT) {
        order[count++] = (uint8_t)strtol(p, &p, 10);
        if (*p == ',') p++;
    }
    if (count != APP_UI_PAGE_COUNT) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid order");
        return ESP_OK;
    }

    app_state_set_ui_pages(mask, home, order);
    app_ui_apply_page_layout();
    app_screen_wake();
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t wifi_scan_get_handler(httpd_req_t *req) {
    s_scan_in_progress = true;
    wifi_scan_config_t sc = {0};
    sc.show_hidden = false;
    esp_err_t err = esp_wifi_scan_start(&sc, true);
    s_scan_in_progress = false;

    if (err != ESP_OK) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "[]");
    }

    uint16_t ap_num = 0;
    esp_wifi_scan_get_ap_num(&ap_num);
    if (ap_num == 0) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "[]");
    }
    if (ap_num > 20) ap_num = 20;

    wifi_ap_record_t *recs = calloc(ap_num, sizeof(wifi_ap_record_t));
    if (recs == NULL) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "[]");
    }
    if (esp_wifi_scan_get_ap_records(&ap_num, recs) != ESP_OK) {
        free(recs);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "[]");
    }

    // Sort strongest RSSI first
    for (uint16_t i = 0; i < ap_num; i++) {
        for (uint16_t j = i + 1; j < ap_num; j++) {
            if (recs[j].rssi > recs[i].rssi) {
                wifi_ap_record_t tmp = recs[i];
                recs[i] = recs[j];
                recs[j] = tmp;
            }
        }
    }

    char *json = malloc(2048);
    if (json == NULL) {
        free(recs);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "[]");
    }
    size_t pos = 0;
    json[pos++] = '[';
    int emitted = 0;
    for (uint16_t i = 0; i < ap_num && emitted < 15 && pos + 96 < 2048; i++) {
        const char *ssid = (const char *)recs[i].ssid;
        if (ssid[0] == '\0') continue;
        // Deduplicate SSID (keep strongest since already sorted)
        bool dup = false;
        for (uint16_t k = 0; k < i; k++) {
            if (strcmp((const char *)recs[k].ssid, ssid) == 0) {
                dup = true;
                break;
            }
        }
        if (dup) continue;

        if (emitted > 0) json[pos++] = ',';
        pos += (size_t)snprintf(json + pos, 2048 - pos, "{\"ssid\":\"");
        for (size_t c = 0; ssid[c] != '\0' && pos + 40 < 2048; c++) {
            if (ssid[c] == '"' || ssid[c] == '\\') json[pos++] = '\\';
            if ((unsigned char)ssid[c] >= 0x20) json[pos++] = ssid[c];
        }
        pos += (size_t)snprintf(json + pos, 2048 - pos, "\",\"rssi\":%d,\"auth\":%d}",
                                (int)recs[i].rssi, recs[i].authmode == WIFI_AUTH_OPEN ? 0 : 1);
        emitted++;
    }
    json[pos++] = ']';
    json[pos] = '\0';

    free(recs);
    httpd_resp_set_type(req, "application/json");
    esp_err_t res = httpd_resp_sendstr(req, json);
    free(json);
    return res;
}

static esp_err_t wifi_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    char ssid[33] = {0};
    char pass[65] = {0};
    if (!get_query_param(req, "ssid", ssid, sizeof(ssid)) || ssid[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing ssid");
        return ESP_OK;
    }
    (void)get_query_param(req, "pass", pass, sizeof(pass));

    if (wifi_save_creds(ssid, pass) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "nvs save failed");
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "Saved, rebooting...");
    xTaskCreate(delayed_restart_task, "wifi_reboot", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t ota_post_handler(httpd_req_t *req) {
    if (!check_pin_auth(req)) return ESP_OK;
    app_event_t ev = {.type = APP_EVENT_SET_HEATING};
    ev.value.b = false;
    (void)app_events_post(&ev, 0);

    if (req->content_len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty firmware");
        return ESP_OK;
    }

    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
    if (update_part == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition");
        return ESP_OK;
    }

    esp_ota_handle_t ota_handle = 0;
    esp_err_t err = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "esp_ota_begin failed");
        return ESP_OK;
    }

    char *buf = malloc(4096);
    if (buf == NULL) {
        esp_ota_abort(ota_handle);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
        return ESP_OK;
    }

    int remaining = req->content_len;
    while (remaining > 0) {
        int to_read = remaining > 4096 ? 4096 : remaining;
        int recv_len = httpd_req_recv(req, buf, to_read);
        if (recv_len <= 0) {
            if (recv_len == HTTPD_SOCK_ERR_TIMEOUT) continue;
            free(buf);
            esp_ota_abort(ota_handle);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Receive error");
            return ESP_OK;
        }
        err = esp_ota_write(ota_handle, buf, recv_len);
        if (err != ESP_OK) {
            free(buf);
            esp_ota_abort(ota_handle);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA write failed");
            return ESP_OK;
        }
        remaining -= recv_len;
    }
    free(buf);

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid firmware image");
        return ESP_OK;
    }

    err = esp_ota_set_boot_partition(update_part);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Set boot partition failed");
        return ESP_OK;
    }

    httpd_resp_sendstr(req, "OTA 升级成功，设备即将自动重启...");
    xTaskCreate(delayed_restart_task, "ota_reboot", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static void start_http_server(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 6144;
    config.max_uri_handlers = 14;

    if (httpd_start(&s_httpd, &config) != ESP_OK) return;

    static const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_get_handler},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get_handler},
        {.uri = "/api/pd_info", .method = HTTP_GET, .handler = pd_info_get_handler},
        {.uri = "/api/unlock", .method = HTTP_POST, .handler = unlock_post_handler},
        {.uri = "/api/lock/set", .method = HTTP_POST, .handler = lock_set_post_handler},
        {.uri = "/api/heat", .method = HTTP_POST, .handler = heat_post_handler},
        {.uri = "/api/preset/apply", .method = HTTP_POST, .handler = preset_apply_post_handler},
        {.uri = "/api/preset/set", .method = HTTP_POST, .handler = preset_set_post_handler},
        {.uri = "/api/config", .method = HTTP_POST, .handler = config_post_handler},
        {.uri = "/api/ui/pages", .method = HTTP_POST, .handler = ui_pages_post_handler},
        {.uri = "/api/wifi/scan", .method = HTTP_GET, .handler = wifi_scan_get_handler},
        {.uri = "/api/wifi", .method = HTTP_POST, .handler = wifi_post_handler},
        {.uri = "/api/ota", .method = HTTP_POST, .handler = ota_post_handler},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_httpd, &uris[i]);
    }
}

void app_service_wifi_web_start(void) {
    if (s_wifi_mutex == NULL) {
        s_wifi_mutex = xSemaphoreCreateMutex();
    }

    wifi_load_creds();

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(ev_err);
    }

    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t werr = esp_wifi_init(&cfg);
    if (werr != ESP_OK) {
        char ebuf[48];
        snprintf(ebuf, sizeof(ebuf), "INIT ERR %s", esp_err_to_name(werr));
        set_wifi_status(ebuf);
        return;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    if (s_sta_ssid[0] != '\0') {
        wifi_config_t sta_cfg = {0};
        snprintf((char *)sta_cfg.sta.ssid, sizeof(sta_cfg.sta.ssid), "%s", s_sta_ssid);
        snprintf((char *)sta_cfg.sta.password, sizeof(sta_cfg.sta.password), "%s", s_sta_pass);
        sta_cfg.sta.threshold.authmode = (s_sta_pass[0] != '\0') ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        sta_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        sta_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
        sta_cfg.sta.pmf_cfg.capable = true;
        sta_cfg.sta.pmf_cfg.required = false;

        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_start());
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_ps(WIFI_PS_NONE));
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_max_tx_power(40));
        xTaskCreate(wifi_sta_watchdog_task, "wifi_wdog", 2560, NULL, 4, NULL);
    } else {
        start_ap_fallback_now();
    }

    start_http_server();
}

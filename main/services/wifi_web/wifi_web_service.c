#include "wifi_web_service.h"

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_events.h"
#include "app_state.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#define TAG "wifi_web"

#define WIFI_NVS_NAMESPACE "wifi"
#define WIFI_NVS_KEY_SSID "ssid"
#define WIFI_NVS_KEY_PASS "pass"
#define WIFI_AP_SSID "ESP-PD-Heater"
#define WIFI_AP_PASS "12345678"
#define WIFI_DEFAULT_SSID ""
#define WIFI_DEFAULT_PASS ""
#define WIFI_STA_MAX_RETRY 8

static SemaphoreHandle_t s_wifi_mutex = NULL;
static char s_wifi_status[64] = "INIT";
static char s_sta_ssid[33] = {0};
static char s_sta_pass[65] = {0};
static int s_sta_retry = 0;
static int s_last_disc_reason = 0;
static bool s_ap_fallback_active = false;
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

static void wifi_diag_scan_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(1500));
    wifi_scan_config_t sc = {0};
    sc.show_hidden = false;
    if (esp_wifi_scan_start(&sc, true) == ESP_OK) {
        uint16_t ap_num = 0;
        esp_wifi_scan_get_ap_num(&ap_num);
        int8_t best_rssi = -127;
        if (ap_num > 0) {
            uint16_t fetch = ap_num > 10 ? 10 : ap_num;
            wifi_ap_record_t *recs = calloc(fetch, sizeof(wifi_ap_record_t));
            if (recs) {
                if (esp_wifi_scan_get_ap_records(&fetch, recs) == ESP_OK) {
                    for (uint16_t i = 0; i < fetch; i++) {
                        if (recs[i].rssi > best_rssi) best_rssi = recs[i].rssi;
                    }
                }
                free(recs);
            }
        }
        char next[64];
        if (ap_num > 0) {
            snprintf(next, sizeof(next), "AP R:%d S:%u %ddB", s_last_disc_reason, (unsigned)ap_num, (int)best_rssi);
        } else {
            snprintf(next, sizeof(next), "AP R:%d S:0", s_last_disc_reason);
        }
        set_wifi_status(next);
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

static void delayed_restart_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

static void start_ap_fallback(void) {
    if (s_ap_fallback_active) return;
    s_ap_fallback_active = true;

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
    set_wifi_status("AP 192.168.4.1");
    xTaskCreate(wifi_diag_scan_task, "wifi_scan", 3072, NULL, 4, NULL);
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        set_wifi_status("STA...");
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *dis = (wifi_event_sta_disconnected_t *)event_data;
        const int reason = dis ? (int)dis->reason : 0;
        s_last_disc_reason = reason;
        if (!s_ap_fallback_active) {
            if (s_sta_retry < WIFI_STA_MAX_RETRY) {
                s_sta_retry++;
                char rbuf[48];
                snprintf(rbuf, sizeof(rbuf), "STA R:%d %d/%d", reason, s_sta_retry, WIFI_STA_MAX_RETRY);
                set_wifi_status(rbuf);
                esp_wifi_connect();
            } else {
                start_ap_fallback();
            }
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        s_sta_retry = 0;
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

static const char INDEX_HTML[] =
    "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>ESP-PD-Heater</title><style>"
    "body{margin:0;padding:12px;background:#111;color:#eee;font-family:system-ui,sans-serif;max-width:520px;margin:auto}"
    ".card{background:#1c1c1c;border:1px solid #2e2e2e;border-radius:10px;padding:12px;margin-bottom:12px}"
    "h2{margin:0 0 10px;font-size:16px;color:#88c0d0}"
    ".big{font-size:36px;font-weight:700;display:flex;align-items:baseline;justify-content:space-between}"
    ".badge{font-size:14px;padding:4px 10px;border-radius:99px;background:#333;color:#bbb}"
    ".badge.on{background:#145a4f;color:#1ad1b2}"
    ".grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}"
    ".stat{background:#252525;border-radius:8px;padding:8px;text-align:center;font-size:13px}"
    ".stat b{display:block;font-size:16px;margin-top:2px;color:#fff}"
    "button{border:0;border-radius:8px;padding:10px;font-size:15px;font-weight:600;cursor:pointer;color:#fff;background:#2b5b6c}"
    "button:active{opacity:.8}.btn-on{background:#148f77}.btn-off{background:#b03a2e}.btn-m{background:#252525;border:1px solid #444}"
    ".btn-m.act{background:#145a4f;border-color:#1ad1b2}"
    ".row{display:flex;gap:8px;align-items:center;margin-top:8px}"
    "input{background:#252525;border:1px solid #444;color:#fff;border-radius:6px;padding:7px;width:100%;box-sizing:border-box}"
    "label{font-size:13px;color:#aaa;white-space:nowrap}.msg{font-size:13px;color:#1ad1b2;margin-top:6px;min-height:18px}"
    "</style></head><body>"
    "<div class='card'><div class='big'><span><span id='t'>--</span>℃ <small style='font-size:16px;color:#888'>/ <span id='tg'>--</span>℃</small></span>"
    "<span id='st' class='badge'>空闲</span></div>"
    "<div class='grid'><div class='stat'>电压<b id='v'>--</b></div><div class='stat'>电流<b id='c'>--</b></div><div class='stat'>功率<b id='p'>--</b></div></div>"
    "<div class='row'><button class='btn-on' style='flex:1' onclick='setHeat(1)'>开启加热</button>"
    "<button class='btn-off' style='flex:1' onclick='setHeat(0)'>停止加热</button></div></div>"
    "<div class='card'><h2>记忆温度槽（点击切换并加热）</h2><div class='grid'>"
    "<button id='m0' class='btn-m' onclick='applyM(0)'>M1<br>--℃</button>"
    "<button id='m1' class='btn-m' onclick='applyM(1)'>M2<br>--℃</button>"
    "<button id='m2' class='btn-m' onclick='applyM(2)'>M3<br>--℃</button></div>"
    "<div class='row'><input id='i0' type='number' min='0' max='300' placeholder='M1'>"
    "<input id='i1' type='number' min='0' max='300' placeholder='M2'>"
    "<input id='i2' type='number' min='0' max='300' placeholder='M3'>"
    "<button onclick='saveM()'>保存</button></div></div>"
    "<div class='card'><h2>常用参数</h2>"
    "<div class='row'><label>目标温度</label><input id='cfg_t' type='number' min='0' max='300'><label>最大功率W</label><input id='cfg_p' type='number' min='5' max='140'></div>"
    "<div class='row'><label>采样电阻mR</label><input id='cfg_r' type='number' min='1' max='20'><button onclick='saveCfg()'>保存参数</button></div>"
    "<div class='row'><label>KP</label><input id='cfg_kp' type='number'><label>KI</label><input id='cfg_ki' type='number' step='0.01'><label>KD</label><input id='cfg_kd' type='number'><button onclick='savePid()'>保存PID</button></div></div>"
    "<div class='card'><h2>Wi-Fi 配网（2.4GHz）</h2><div style='font-size:12px;color:#888;margin-bottom:6px'>当前: <span id='wf'>--</span></div>"
    "<div class='row'><input id='ssid' placeholder='Wi-Fi 名称 (2.4G)'><input id='pass' type='password' placeholder='Wi-Fi 密码'></div>"
    "<div class='row'><button style='width:100%' onclick='saveWifi()'>保存 Wi-Fi 并重启连接</button></div></div>"
    "<div class='card'><h2>无线 OTA 升级</h2>"
    "<div class='row'><input id='ota_f' type='file' accept='.bin'><button onclick='doOta()'>上传升级</button></div>"
    "<div id='ota_m' class='msg'></div></div>"
    "<script>let init=false;"
    "async function refresh(){try{let r=await fetch('/api/status');let d=await r.json();"
    "document.getElementById('t').innerText=d.temp!==null?d.temp.toFixed(1):'---';"
    "document.getElementById('tg').innerText=d.target;"
    "let st=document.getElementById('st');st.innerText=d.heating?'加热中':'空闲';st.className='badge'+(d.heating?' on':'');"
    "document.getElementById('v').innerText=d.volt.toFixed(1)+'V';"
    "document.getElementById('c').innerText=d.curr.toFixed(2)+'A';"
    "document.getElementById('p').innerText=d.power.toFixed(1)+'W';"
    "document.getElementById('wf').innerText=d.wifi+(d.ssid?' ('+d.ssid+')':'');"
    "for(let i=0;i<3;i++){let b=document.getElementById('m'+i);b.innerHTML='M'+(i+1)+'<br>'+d.presets[i]+'℃';"
    "b.className='btn-m'+(d.heating&&d.target===d.presets[i]?' act':'');}"
    "if(!init){init=true;for(let i=0;i<3;i++)document.getElementById('i'+i).value=d.presets[i];"
    "document.getElementById('cfg_t').value=d.target;document.getElementById('cfg_p').value=d.max_power;"
    "document.getElementById('cfg_r').value=d.shunt_res;document.getElementById('cfg_kp').value=d.kp;"
    "document.getElementById('cfg_ki').value=d.ki.toFixed(3);document.getElementById('cfg_kd').value=d.kd;"
    "document.getElementById('ssid').value=d.ssid||'';}}catch(e){}}"
    "async function post(u){let r=await fetch(u,{method:'POST'});let t=await r.text();if(!r.ok)alert(t);refresh();}"
    "function setHeat(v){post('/api/heat?on='+v);}"
    "function applyM(i){post('/api/preset/apply?idx='+i);}"
    "async function saveM(){for(let i=0;i<3;i++){let v=document.getElementById('i'+i).value;if(v!=='')await post('/api/preset/set?idx='+i+'&temp='+v);}alert('记忆槽已保存');}"
    "function saveCfg(){let t=document.getElementById('cfg_t').value,p=document.getElementById('cfg_p').value,r=document.getElementById('cfg_r').value;post('/api/config?target='+t+'&max_power='+p+'&shunt_res='+r);}"
    "function savePid(){let kp=document.getElementById('cfg_kp').value,ki=document.getElementById('cfg_ki').value,kd=document.getElementById('cfg_kd').value;post('/api/config?kp='+kp+'&ki='+ki+'&kd='+kd);}"
    "function saveWifi(){let s=encodeURIComponent(document.getElementById('ssid').value),p=encodeURIComponent(document.getElementById('pass').value);if(!s){alert('请输入 Wi-Fi 名称');return;}post('/api/wifi?ssid='+s+'&pass='+p);alert('已保存，设备正在重启连接...');}"
    "function doOta(){let f=document.getElementById('ota_f').files[0];if(!f){alert('请先选择 .bin 固件文件');return;}"
    "let m=document.getElementById('ota_m');let xhr=new XMLHttpRequest();xhr.open('POST','/api/ota',true);"
    "xhr.upload.onprogress=e=>{if(e.lengthComputable)m.innerText='上传中 '+Math.round(e.loaded*100/e.total)+'%';};"
    "xhr.onload=()=>{m.innerText=xhr.responseText;};xhr.onerror=()=>{m.innerText='上传失败';};xhr.send(f);}"
    "refresh();setInterval(refresh,1000);</script></body></html>";

static esp_err_t index_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_get_handler(httpd_req_t *req) {
    app_state_t st = {0};
    app_state_snapshot(&st);

    char wf[64];
    app_wifi_get_status_str(wf, sizeof(wf));

    char temp_str[16];
    if (isfinite(st.temp.pt1000)) {
        snprintf(temp_str, sizeof(temp_str), "%.1f", (double)st.temp.pt1000);
    } else {
        snprintf(temp_str, sizeof(temp_str), "null");
    }

    char json[384];
    snprintf(json,
             sizeof(json),
             "{\"temp\":%s,\"target\":%u,\"heating\":%s,\"volt\":%.2f,\"curr\":%.2f,\"power\":%.1f,"
             "\"presets\":[%u,%u,%u],\"max_power\":%u,\"shunt_res\":%u,\"kp\":%.0f,\"ki\":%.3f,\"kd\":%.0f,"
             "\"wifi\":\"%s\",\"ssid\":\"%s\"}",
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
             (double)st.temp.pid.kp,
             (double)st.temp.pid.ki,
             (double)st.temp.pid.kd,
             wf,
             s_sta_ssid);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t heat_post_handler(httpd_req_t *req) {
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
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t preset_apply_post_handler(httpd_req_t *req) {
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
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t preset_set_post_handler(httpd_req_t *req) {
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

static esp_err_t wifi_post_handler(httpd_req_t *req) {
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
    config.max_uri_handlers = 10;

    if (httpd_start(&s_httpd, &config) != ESP_OK) return;

    static const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_get_handler},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get_handler},
        {.uri = "/api/heat", .method = HTTP_POST, .handler = heat_post_handler},
        {.uri = "/api/preset/apply", .method = HTTP_POST, .handler = preset_apply_post_handler},
        {.uri = "/api/preset/set", .method = HTTP_POST, .handler = preset_set_post_handler},
        {.uri = "/api/config", .method = HTTP_POST, .handler = config_post_handler},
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
    } else {
        start_ap_fallback();
    }

    start_http_server();
}

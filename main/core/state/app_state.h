#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "pid_ctrl.h"

#define NVS_NAMESPACE "storage"                   // NVS 命名空间
#define NVS_KEY_PCB_RESISTANCE "pcbR"             // 铝基板 在 20℃ 时的阻值
#define NVS_KEY_SUPPLY_MAX_POWER "sMaxPwr"        // 电源最大功率限制
#define NVS_KEY_PID_EXPECT_TEMP "pExpTmp"         // PID 目标温度
#define NVS_KEY_PID_KP "pKp"                      // PID 比例系数
#define NVS_KEY_PID_KI "pKi"                      // PID 积分系数
#define NVS_KEY_PID_KD "pKd"                      // PID 微分系数
#define NVS_KEY_BUZZER_VOLUME "bVol"              // 蜂鸣器音量
#define NVS_KEY_BUZZER_NOTE "bNote"               // 蜂鸣器音符
#define NVS_KEY_BRIGHTNESS "br"                   // 屏幕亮度
#define NVS_KEY_UPPER_DIVIDER_RESISTANCE "uDivR"  // 上分压电阻
#define NVS_KEY_ADC_OFFSET "adcOffset"            // ADC 偏移校准值
#define NVS_KEY_TILT_THRESHOLD "tThres"           // 倾倒阈值角度
#define NVS_KEY_SHUNT_RESISTANCE "shuntR"         // INA226 采样电阻值(mΩ)
#define NVS_KEY_MIN_VOLTAGE "minVolt"             // 最低加热电压(V)
#define NVS_KEY_SOFT_START_TIME "rampS"           // 缓启动时间(s), 0=关闭
#define NVS_KEY_PRESET_TEMP_0 "pPre0"             // 记忆温度槽 1
#define NVS_KEY_PRESET_TEMP_1 "pPre1"             // 记忆温度槽 2
#define NVS_KEY_PRESET_TEMP_2 "pPre2"             // 记忆温度槽 3
#define NVS_KEY_HEAT_TIMER_MIN "hTimerMin"        // 定时自动停止加热时间(分钟), 0=关闭
#define NVS_KEY_AUTO_PD_POWER "autoPdPwr"         // 自动识别PD报文并设置最大功率(0=关,1=开)
#define NVS_KEY_LAST_PD_POWER "lastPdW"           // 上次识别到的PD适配器标称功率(W)
#define NVS_KEY_SCREEN_SLEEP_S "scrSlpS"          // 屏幕待机息屏时间(秒), 0=常亮
#define NVS_KEY_UI_PAGE_MASK "uiPgMask"           // 滚轮可见页面位掩码(10-bit)
#define NVS_KEY_UI_HOME_PAGE "uiHomePg"           // 开机默认主页索引(0..9)
#define NVS_KEY_UI_PAGE_ORDER "uiPgOrd"           // 页面排列顺序(10字节)

#define APP_TEMP_PRESET_COUNT 3
#define APP_TEMP_PRESET_MIN_C 0
#define APP_TEMP_PRESET_MAX_C 300
#define APP_AUTO_OFF_MAX_MIN 180
#define APP_SCREEN_SLEEP_MAX_S 3600
#define APP_UI_PAGE_COUNT 10
#define APP_UI_PAGE_MASK_ALL ((1U << APP_UI_PAGE_COUNT) - 1U)
#define APP_UI_DEFAULT_HOME_PAGE 3

// 全局状态结构体
typedef struct {
    struct {
        bool on;                      // 加热开关状态
        uint32_t start_time;          // 加热开始时间(ms)
        bool is_temp_reached;         // 是否已达到目标温度
        uint16_t pcb_r_at_20c;        // 铝基板 在 20℃ 时的阻值
        uint8_t supply_max_power;     // 电源最大功率限制
        uint8_t soft_start_time_s;    // 缓启动时间(s), 0=关闭
        uint16_t auto_off_min;        // 定时自动停止时间(分钟), 0=关闭
        bool auto_pd_power;           // 是否根据PD报文自动设置最大功率
        uint16_t last_pd_power_w;     // 上次识别到的PD适配器标称功率(W)
        uint32_t pwm_max_duty;        // pwm 最大占空比
        uint32_t pwm_current_duty;    // pwm 当前占空比
    } heating;

    struct {
        float pt1000;                                // PT1000 温度
        float chip;                                  // 芯片温度
        uint16_t pid_target;                         // PID 目标温度
        uint16_t presets[APP_TEMP_PRESET_COUNT];     // 记忆温度预设槽(℃)
        pid_ctrl_parameter_t pid;                    // PID 参数
        pid_ctrl_block_handle_t pid_ctrl;            // PID 控制器句柄
    } temp;

    struct {
        uint16_t upper_div_r;  // 上分压电阻
        int16_t offset;        // ADC 偏移校准值
        float voltage;         // ADC 电压值
    } adc;

    struct {
        float voltage;        // 电压
        float current;        // 电流
        float power;          // 功率
        float shunt_voltage;  // 分流电压
        uint8_t shunt_res;    // 采样电阻值(mΩ), 范围1-20
        uint8_t min_voltage;  // 最低加热电压(V), 范围4-20
    } power;

    struct {
        uint8_t brightness;     // 屏幕亮度
        uint8_t buzzer_volume;  // 蜂鸣器音量
        uint8_t buzzer_note;    // 蜂鸣器音符
        uint16_t screen_sleep_s; // 屏幕待机息屏时间(秒), 0=常亮
        uint16_t ui_page_mask;   // 可见页面位掩码
        uint8_t ui_home_page;    // 默认主页(0..9)
        uint8_t ui_page_order[APP_UI_PAGE_COUNT]; // 页面顺序
    } config;

    struct {
        float tilt_angle;        // 倾斜角度
        uint8_t tilt_threshold;  // 倾倒阈值角度
    } lis2dh12;

    struct {
        bool nvs_need_save;        // 是否需要保存配置
        bool data_record_restart;  // 是否需要重新开始记录
    } system;
} app_state_t;

// 全局状态对象声明
extern app_state_t g_state;

// 并发：状态互斥锁与快照
void app_state_lock(void);
void app_state_unlock(void);
void app_state_snapshot(app_state_t *out);

// 核心功能函数
void app_state_init(void);
void app_state_load(void);  // 从NVS加载状态
void app_state_save(void);  // 保存状态到NVS

// 关键状态变更函数(只保留最重要的几个)
void app_state_set_heating(bool on);  // 设置加热状态
void app_state_update_pid(void);      // 更新PID参数

// 配置/参数设置（内部会标记需要保存到 NVS）
void app_state_set_pid_target(uint16_t target_temp);
void app_state_set_temp_preset(uint8_t idx, uint16_t target_temp);
void app_state_set_pid_kp(float kp);
void app_state_set_pid_ki(float ki);
void app_state_set_pid_kd(float kd);
void app_state_set_supply_max_power(uint8_t max_power_w);
void app_state_set_pcb_r_at_20c(uint16_t pcb_r_at_20c_x100);
void app_state_set_upper_div_r(uint16_t upper_div_r);
void app_state_set_adc_offset(int16_t offset_mv);
void app_state_set_brightness(uint8_t brightness_percent);
void app_state_set_buzzer_volume(uint8_t volume_percent);
void app_state_set_buzzer_note(uint8_t note);
void app_state_set_tilt_threshold(uint8_t threshold_deg);
void app_state_set_shunt_res(uint8_t shunt_res_mohm);  // 1-20
void app_state_set_min_voltage(uint8_t min_voltage_v); // 4-20
void app_state_set_soft_start_time(uint8_t soft_start_time_s); // 0-10
void app_state_set_auto_off_min(uint16_t minutes);             // 0-180, 0=关闭
void app_state_set_auto_pd_power(bool enabled);
void app_state_set_last_pd_power_w(uint16_t power_w);
void app_state_set_screen_sleep_s(uint16_t seconds);           // 0-3600, 0=常亮
void app_state_set_ui_pages(uint16_t mask, uint8_t home_page, const uint8_t order[APP_UI_PAGE_COUNT]);
void app_state_set_data_record_restart(bool restart);

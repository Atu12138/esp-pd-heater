# esp-pd-heater（记忆温度槽修改版）

基于 [0wQ/esp-pd-heater](https://github.com/0wQ/esp-pd-heater) 二次开发，原硬件开源地址：[立创开源硬件平台 - PD3.2 加热台 / 暖手宝 ESP-PD-HEATER](https://oshwhub.com/azunya/esp-pd-heater)。

> **分支选择**：
> - `main`（当前）：**纯净离线版**（仅新增 3 组记忆温度槽，无需改动硬件，适合原板未焊天线的机器）。
> - [`wifi-ota`](https://github.com/Atu12138/esp-pd-heater/tree/wifi-ota)：**Wi-Fi 网页控制台 + 无线 OTA 固件升级版**（包含 3 组记忆温度槽 + 手机/电脑网页控制 + 无线 OTA 升级，需补焊 3 颗射频元件，分支内附完整元件清单、焊接标注图与网页截图）。

## 本分支新增功能：3 槽记忆温度（M1 / M2 / M3）

在默认主界面右侧紧邻位置新增了 **记忆温度预设页**，开机往右拨 1 格即可进入：

- **默认预设**：`M1 = 100℃`、`M2 = 200℃`、`M3 = 250℃`（支持自定义并保存在 NVS，断电不丢失）。
- **一键切换并加热**：左右拨动选中槽位，**短按**立即将恒温目标温度切换为该槽位温度并自动开启加热（保留欠压拦截保护）。
- **自定义记忆温度**：选中槽位后**长按**进入橙色编辑态（`EDIT M1/M2/M3`），左右拨动调温（`0~300℃`，支持快拨加速），**短按**保存写入 NVS，**长按**取消修改。

---

## 使用 ESP Flash Download Tool 烧录

本项目目标芯片为 `ESP32-C3`，`ESP Flash Download Tool` 可从乐鑫官方页面下载：

- https://docs.espressif.com/projects/esp-test-tools/zh_CN/latest/esp32/production_stage/tools/flash_download_tool.html

### 方法一：单文件烧录

烧录打包后的单文件合并镜像：

1. 打开 `ESP Flash Download Tool`
2. 选择 `ChipType = ESP32-C3`、`WorkMode = Develop`、`LoadMode = UART`
3. 添加 `merged-firmware.bin`，地址填 `0x0`
4. 设置 `SPI SPEED = 80MHz`、`SPI MODE = DIO`、`FLASH SIZE = 4MB`
5. 选择正确的 `COM` 口和波特率，点击 `START`

### 方法二：多文件烧录（保留 NVS 参数）

按 `dist/flash_project_args` 中列出的地址烧录各个文件：

```text
--flash_mode dio --flash_freq 80m --flash_size 4MB
```

将 `flash_project_args` 后续每一行的 `地址 + 文件名` 填入 `Download Path Config` 并勾选，其余参数同上，点击 `START`。

---

## 使用 esptool 烧录

安装：

```sh
python -m pip install --upgrade esptool
```

方法一：使用参数文件（保留 NVS）

```sh
python -m esptool --chip esp32c3 --port COM5 --baud 460800 write_flash -z @flash_project_args
```

方法二：烧录合并镜像

```sh
python -m esptool --chip esp32c3 --port COM5 --baud 460800 write_flash -z 0x0 merged-firmware.bin
```

---

## LCD 型号自动切换

本项目支持两种 ST7735 的 LCD 版本：`HSD` 和 `BOE`。

- 完整擦除后首次启动默认使用 `HSD`；
- 在 UI 中未启动加热前，每次上电都会在两种 LCD 版本之间自动切换：`HSD -> BOE -> HSD -> ...`；
- 如果画面反色或偏移，**不要启动加热，直接断电重启一次**；
- 当屏幕显示正常后，**启动一次加热**即可锁定当前 LCD 版本到 NVS（命名空间 `lcd`），后续重启不再切换。

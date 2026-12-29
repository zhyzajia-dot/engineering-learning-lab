# Engineering Learning Lab · 嵌入式与控制工程实践库

> **在线交互式作品集（推荐浏览）**：**[https://zhyzajia-dot.github.io/engineering-learning-lab/](https://zhyzajia-dot.github.io/engineering-learning-lab/)**  
> 含 **60GHz 雷达双尺度 EMA 状态机** 与 **20kHz / 11-bit 180° 错相 PWM** 实时交互示波器、商业化项目系统架构图与板级硬件排错纪实。

**张俊豪** · 广州理工学院 · 电子信息工程（2024 级）  
专注 **ESP32-S3（ESP-IDF / PlatformIO / FreeRTOS）**、**TI MSPM0G3507**、**嘉楠 K230**、**60GHz 毫米波雷达**与端云物联固件研发。

---

## 一、三大开源工程总览

| 目录 | 平台 / 语言 | 工程定位与核心模块 |
| :--- | :--- | :--- |
| [`esp32-radar/`](esp32-radar) | ESP32-S3 · C/C++ · MQTT | **60GHz 毫米波雷达多版本固件**：包含 `current-server-wechat/`（自有服务器 + 微信小程序联调版）、`tuya-tuyalink/`（涂鸦 TuyaLink 平台接入版）、`legacy-mqtt-influxdb/`（MQTT + InfluxDB 时序架构旧版）。 |
| [`mspm0-pid-car/`](mspm0-pid-car) | TI MSPM0G3507 · C · Python | **闭环 PID 运动控制小车**（2026 全国电赛广东赛区二等奖同平台实践）：含 `pid-lab/`（电机/编码器/MPU/ESP8266 无线调参实验平台、`HOST/` 上位机遥测与整圈自动调参、`build_*.ps1` 构建脚本）及 `working-car/`（`RACE_CTRL` / `DISPLAY` / `UI` 完整跑车工程）。 |
| [`k230-pid-gimbal/`](k230-pid-gimbal) | 嘉楠 K230 · Python · UART | **视觉目标追踪与自动 PID 云台**：包含 `auto_pid_tracker.py`（端侧目标追踪与自动 PID 调参主程序）与 `host/`（电脑端调参界面及参数文件）。 |

---

## 二、仓库目录结构

```text
engineering-learning-lab/
├── docs/                      # 在线交互式作品集站点（GitHub Pages 发布源）
│   ├── index.html
│   ├── style.css
│   ├── app.js
│   ├── images/                # 实拍图无感替换槽位
│   └── .nojekyll
├── esp32-radar/               # ESP32-S3 毫米波雷达多平台接入工程
│   ├── current-server-wechat/ # 自有服务器 + 微信小程序联调版本
│   ├── tuya-tuyalink/         # 涂鸦 TuyaLink 接入版本
│   └── legacy-mqtt-influxdb/  # MQTT + InfluxDB 历史版本
├── mspm0-pid-car/             # TI MSPM0G3507 闭环 PID 小车工程
│   ├── pid-lab/               # 整圈自动调参实验台（Guard40 固件 + HOST 工具）
│   └── working-car/           # 实际运行小车工程（循迹 / 显示 / 姿态控制）
└── k230-pid-gimbal/           # 嘉楠 K230 视觉追踪与云台自动调参工程
    ├── auto_pid_tracker.py
    └── host/
```

---

## 三、关联商用终端项目（架构与演示见在线作品集）

商业化量产代码按保密要求不予公开，核心架构、量化指标与硬件排错过程已整理至 **[在线作品集](https://zhyzajia-dot.github.io/engineering-learning-lab/)**：

- **RDA-SS01 睡眠雷达 AI 助眠台灯（《光眠智芯》）** — *2026 iCAN 全国总决赛二等奖*：非对称双尺度体动 EMA、S0~S4 渐进声光助眠与 4 态起夜微光、内部 DRAM 栈写 Flash 安全校验、20kHz/11-bit 180° 错相调光、雷达 300mA 脉冲耦合 +5V 排错与仓库瘦身净减 11.4 万行。
- **60GHz 毫米波康养雷达商用平台（R60ABD1 / AFD1 / BFD1）**：GPIO45 一码多板、Wi-Fi/ML307C 4G 双网容灾、串口防截断（32 万+ 项回归验证）、11KB 剩余堆 `esp_ota_*` 底层直写与端云小程序闭环联调。

---

## 四、联系交流

- **邮箱**：`3287212462@qq.com`
- **在线作品集**：[https://zhyzajia-dot.github.io/engineering-learning-lab/](https://zhyzajia-dot.github.io/engineering-learning-lab/)

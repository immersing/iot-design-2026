# 固件代码目录 · VS Code + PlatformIO (Arduino) · ESP32-S3（第2组）

> **课程核心原则**：不要一上来就堆整体代码！请严格按下面 3 个阶段推进，每个阶段跑通后提交一次 Git commit 并记入 `docs/04-迭代日志-第2组.md`。
> **技术路线**：经老师同意使用自备 **ESP32-S3（DevKitC / N16R8）** 开发板，采用 **VS Code + PlatformIO（Arduino 框架）** 进行纯本地闭环开发，不组网不上云。

---

## 1. VS Code 直接上手 4 步指南

> 本机 VS Code 已安装 `PlatformIO IDE`（Core `6.1.18`，已缓存 `espressif32` 平台）与 `Serial Monitor`（`v0.13.1`）扩展，一根 Type-C 线完成供电、烧录与双向串口交互。

1. 在 VS Code 中点击 **File → Open Folder...**，打开 **`firmware/deskguard_esp32s3/`** 目录（等待底部状态栏加载完成）。
2. 点击底部蓝色状态栏里的 **环境名**（如 `env:stage1_board_check`），按需切换 3 个阶段程序：
   - **`stage1_board_check`**（今天就能插板跑）：零传感器验证板载 WS2812 RGB（`GPIO48` 或 `GPIO38`）、`BOOT` 键、USB 双向串口命令与看门狗；
   - **`stage1_sensor_tests`**（周二领传感器后先跑）：自动扫描 I2C 总线识别 `JS01` 具体芯片型号，并每 `500ms` 打印三路原始读数；
   - **`deskguard_main`**（周三/周四主骨架）：FSM 状态机 + 异常检测降级 + 紫灯快闪 + `RECOVERED` 自恢复 + 看门狗。
3. 点击底部状态栏 **`✓`（Build）** 编译、**`→`（Upload）** 烧录。
4. 点击 **`Serial Monitor`**（或底部插头图标），选择对应 `COM` 口、波特率 **`115200`**，即可查看实时输出并输入 `demo` / `real` / `status` / `selftest` 指令。

> ⚠️ **如果插板后串口没打印**：ESP32-S3 常见有 `UART` 和 `USB` 两个 Type-C 口；若插在 `USB`（原生 CDC）口，请打开 `platformio.ini` 取消 `build_flags` 两行注释后重新烧录即可。

---

## 2. 工程目录结构

```text
firmware/
├── README.md
├── deskguard_esp32s3/                     # 可直接用 VS Code 打开的 PlatformIO 工程
│   ├── platformio.ini                     # 3 个环境一键切换配置
│   ├── include/
│   │   ├── pins.h                         # 全部引脚集中定义（改脚只改这里）
│   │   └── config.h                       # 采样节拍、超时保护与待标定阈值
│   └── src/
│       ├── common/
│       │   ├── rgb_indicator.h            # 板载 WS2812 非阻塞灯效封装
│       │   └── rgb_indicator.cpp
│       ├── stage1_board_check.cpp         # 阶段 1A：板载自检（免传感器）
│       ├── stage1_sensor_tests.cpp        # 阶段 1B：I2C 扫芯片 + 单传感器原始值
│       └── stage2_3_deskguard_main.cpp    # 阶段 2/3：FSM + 异常降级 + 看门狗主骨架
├── 01_sensor_tests/                       # 历史/实验记录占位
├── 02_local_loop/
└── 03_fault_tolerant/
```

---

## 3. 原生交互 API 速查

| 配置项 / 模块 | 写法参考 |
| :--- | :--- |
| **WS2812 RGB 灯珠** | 自动兼容 `rgbLedWrite` / `neopixelWrite`（零外部库依赖），引脚 `GPIO48`（或 `GPIO38`） |
| **`BOOT` 按键（`GPIO0`）** | `pinMode(0, INPUT_PULLUP);` + 消抖检测，短按切换**演示模式（20s）/ 实际模式（15min）** |
| **USB 双向串口** | `Serial.begin(115200);`；支持输入 `demo` / `real` / `status` / `selftest`（`stage1_board_check` 另支持 `cycle`） |
| **硬件 I2C（`JS01`）** | `Wire.begin(8, 9);` + `Wire.setTimeOut(50);`（50ms 超时，拔线返回错误码不死机） |
| **超声波测距（`CB01`）** | `pulseIn(ECHO_PIN, HIGH, 25000UL);`（25ms 超时，拔线不阻塞） |
| **光敏采集（`GM01`）** | `analogRead(6);`（`ADC1_CH5`，12 位 `0~4095`） |
| **微动能量计算（FPU）** | 三轴合成加速度去重力偏差 `|sqrt(ax²+ay²+az²) - 1.0|` |
| **调度与安全兜底** | `millis()` 非阻塞分片调度 + `esp_task_wdt` 硬件看门狗 |

> **AI 协作提醒**：AI 辅助修改的每一行代码，2 位组员都必须能讲清“为什么这样写”，周五现场会随机抽问逻辑。

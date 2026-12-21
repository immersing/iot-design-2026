# 固件代码目录 · VS Code + PlatformIO (Arduino) · ESP32-S3（第2组）

> **课程核心原则**：不要一上来就堆整体代码！请严格按下面 3 个阶段推进，每个阶段跑通后提交一次 Git commit 并记入 `docs/04-迭代日志-第2组.md`。
> **技术路线**：经老师同意使用自备 **ESP32-S3（DevKitC / N16R8）** 开发板，采用 **VS Code + PlatformIO（Arduino 框架）** 进行纯本地闭环开发，不组网不上云。

---

## 1. 开发环境与原生交互 API 速查

> 本机 VS Code 已安装 `PlatformIO IDE` 与 `Serial Monitor`（`v0.13.1`）扩展，一根 Type-C 线完成供电、烧录与双向串口交互。

| 配置项 / 库 | 设置 / 写法参考 |
| :--- | :--- |
| **PlatformIO 配置** | `platform = espressif32`、`framework = arduino`、`board = esp32-s3-devkitc-1` |
| **WS2812 RGB 灯珠** | `adafruit/Adafruit NeoPixel`（或板载 `neopixelWrite(RGB_PIN, r, g, b)`），引脚 `GPIO48`（部分板卡为 `GPIO38`，领板后一键实测） |
| **`BOOT` 按键（`GPIO0`）** | `pinMode(0, INPUT_PULLUP);` + 消抖检测，短按切换**演示模式（20s）/ 实际模式（15min）** |
| **USB 双向串口** | `Serial.begin(115200);`（若用原生 USB 口加 `ARDUINO_USB_CDC_ON_BOOT=1`）；支持输入 `demo` / `real` / `status` / `selftest` |
| **硬件 I2C（`JS01`）** | `Wire.begin(8, 9);` + `Wire.setTimeOut(50);`（50ms 超时，拔线返回错误码不死机） |
| **超声波测距（`CB01`）** | `pulseIn(ECHO_PIN, HIGH, 25000UL);`（25ms 超时，约对应 4m 上限，拔线不阻塞） |
| **光敏采集（`GM01`）** | `analogRead(6);`（`ADC1_CH5`，12 位 `0~4095`） |
| **微动能量计算（FPU）** | 三轴合成加速度去重力偏差 `|sqrt(ax²+ay²+az²) - g|` 滑动窗口统计，区分写字翻书与静止放书 |
| **调度与安全兜底** | `millis()` 非阻塞分片调度 + `esp_task_wdt` 硬件看门狗，避免长 `delay()` 与死循环 |

---

## 2. 三阶段工程目录规划

| 目录 | 阶段 | 目标与 ESP32-S3 调试顺序 | 验收标准 |
| :--- | :--- | :--- | :--- |
| `01_sensor_tests/` | 周二下午 ~ 周三上午 | ① 点亮板载 WS2812 彩灯并跑通 USB 双向串口与 `BOOT` 键 → ② 分别跑通 `GM01`（ADC）、`CB01`（`pulseIn` 超时测距）、`JS01`（`Wire` 读 ID 与三轴值） | 每个模块单独上电后串口读数稳定、响应变化正确 |
| `02_local_loop/` | 周三 | 接入 FSM 状态机（`IDLE / STUDYING / AWAY_TIMER / OCCUPY_ALERT`）+ WS2812 彩色编码 + `BOOT`/串口命令切换演示/实际模式 | “采集 → 判断 → 本地彩灯/串口反应”闭环稳定运行 |
| `03_fault_tolerant/` | 周四 ~ 周五 | 加入异常检测、紫灯降级告警与自恢复：`CB01` 超时/遮挡、`JS01` `Wire` NACK/器件 ID 校验、`GM01` 饱和/卡死与强光限幅、拍桌冲击滤波 + `esp_task_wdt` 看门狗 | 拔线/遮挡/强光/放书欺骗均不死机，紫灯与故障码清晰且撤除干扰后自动恢复 |

> **AI 协作提醒**：AI 辅助修改的每一行代码，2 位组员都必须能讲清“为什么这样写”，周五现场会随机抽问逻辑。

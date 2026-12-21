# 固件代码目录 · IAR 8.10 + CC2530F256 裸机开发（第2组）

> **课程核心原则**：不要一上来就堆整体代码！请严格按下面 3 个阶段推进，每个阶段跑通后提交一次 Git commit 并记入 `docs/04-迭代日志-第2组.md`。
> **技术路线**：本次为**纯本地闭环**，直接使用 **`#include <ioCC2530.h>` 裸机开发**，不加载 Z-Stack 协议栈（避免工程庞大、编译慢）。

---

## 1. IAR Embedded Workbench for MCS-51 8.10 工程配置速查

| 配置项 | 设置值（参考旧实验指导书，仅作开发板配置说明） |
| :--- | :--- |
| **头文件** | `#include <ioCC2530.h>` |
| **Device** | `Texas Instruments` → `CC2530F256`（Code: Near / Data: Large / Calling: PDATA stack reentrant） |
| **Linker Command File** | `lnk51ew_cc2530F256.xcl`（如新老版本编译报错改用 `_banked.xcl`） |
| **Debugger Driver** | `Texas Instruments`（`io8051.ddf`，配合 CC Debugger / SmartRF04EB） |
| **系统时钟** | `32MHz` 外部晶振（切换 `CLKCONCMD` 后再初始化 UART0 和 Timer1） |
| **串口 UART0** | `P0_2` / `P0_3`，`115200 bps`（`U0BAUD = 216`，`U0GCR = 11`） |
| **软件时基 Timer1** | 每 `1ms` 产生一次中断，维护全局毫秒计数 `g_tick_ms`（用于非阻塞闪烁、暂离倒计时、防抖） |

> 注：`.gitignore` 已忽略 `Debug/`、`Release/`、`settings/`、`*.dep`、`*.r51`、`*.pbi` 等编译产物，仅保留 `.c`、`.h`、`.ewp`、`.eww` 源码与工程文件。

---

## 2. 三阶段工程目录规划

| 目录 | 阶段 | 目标与 CC2530 调试顺序 | 验收标准 |
| :--- | :--- | :--- | :--- |
| `01_sensor_tests/` | 周二下午 ~ 周三上午 | ① 跑通 UART0 打印与 Timer1 1ms 时基 → ② 分别跑通 `GM01`（ADC/DO）、`CB01`（TRIG/ECHO 计数测距）、`JS01`（软件 I2C 读 ID 与三轴值） | 每个模块单独上电后串口读数稳定、响应变化正确 |
| `02_local_loop/` | 周三 | 接入 FSM 状态机（`IDLE / STUDYING / TEMP_AWAY / OCCUPIED_ABUSE`）+ 板载 `LED1/LED2` + `S1` 切换演示/实际模式 + 可选蜂鸣器 | “采集 → 判断 → 本地反应”闭环稳定运行 |
| `03_fault_tolerant/` | 周四 ~ 周五 | 加入异常检测与自恢复：超声波等待超时防死循环、I2C NACK/器件 ID 校验断线、`GM01` 饱和/卡死检测、遮挡与拍桌冲击滤波 | 拔线/遮挡/强光/放书欺骗均不死机，有明确提示且撤除干扰后自动恢复 |

> **AI 协作提醒**：AI 辅助修改的每一行代码，2 位组员都必须能讲清“为什么这样写”，周五现场会随机抽问逻辑。

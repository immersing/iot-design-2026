#pragma once
// ============================================================================
// pins.h —— DeskGuard ESP32-S3（DevKitC / N16R8）统一引脚定义
// 改引脚只需要改这一个文件，所有阶段程序自动同步。
// ============================================================================

// ---------- 板载原生交互部件 ----------
// 板载 WS2812 全彩 RGB 灯珠：常见为 GPIO48，部分批次为 GPIO38
// 周二/今天烧录 stage1_board_check 后如果灯不亮，把 48 改成 38 再烧一次即可
constexpr uint8_t PIN_RGB_LED = 48;

// 板载 BOOT 按键：上电启动完成后可作为模式切换键（按下为 LOW）
// 注意：GPIO0 是启动选择引脚，不要给它外接强下拉电阻
constexpr uint8_t PIN_BOOT_BTN = 0;

// ---------- 外接 3 个实验室传感器模块 ----------
// 1) 超声波传感器 CB01
// ⚠️ 电平安全提醒：ESP32-S3 IO 口耐压仅 3.3V！
//    如果 CB01 使用 5V 供电，ECHO 输出端必须经 1kΩ + 2kΩ 电阻分压后再接 GPIO5
constexpr uint8_t PIN_US_TRIG = 4;
constexpr uint8_t PIN_US_ECHO = 5;

// 2) 数字三轴加速度模块 JS01（使用硬件 I2C0，3.3V 供电）
constexpr uint8_t PIN_I2C_SDA = 8;
constexpr uint8_t PIN_I2C_SCL = 9;

// 2B) 硬件 I2C1（无面包板时直连 AT24Cxx EEPROM，3.3V 供电）
constexpr uint8_t PIN_I2C1_SDA = 15;
constexpr uint8_t PIN_I2C1_SCL = 16;

// 3) 光敏传感器 GM01（使用 ADC1_CH5，12 位 0~4095，3.3V 供电）
constexpr uint8_t PIN_LIGHT_AO = 6;

// 4) 噪音传感器 ZY01（使用 ADC1_CH6，3.3V 供电，采样 20ms 峰峰值）
constexpr uint8_t PIN_NOISE_AO = 7;

// 5) 副控 ZigBee CC2530 超声波节点 UART 接入（直连 CC2530 P0_3 TX，均为 3.3V 电平）
constexpr uint8_t PIN_ZB_RX    = 18;
constexpr uint8_t PIN_ZB_TX    = 17;

// ---------- 可选扩展 ----------
// 预留外接有源蜂鸣器引脚（非必接项，默认不启用）
constexpr uint8_t PIN_BUZZER = 13;

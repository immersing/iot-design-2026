#pragma once
// ============================================================================
// rgb_indicator.h —— 板载 WS2812 全彩 RGB 非阻塞状态灯效封装
// 零外部库依赖，直接调用 ESP32-S3 Arduino 内置驱动。
// ============================================================================

#include <Arduino.h>

enum RgbPattern : uint8_t {
    RGB_IDLE = 0,          // 空闲：极暗蓝光呼吸待机（方便确认板子在线）
    RGB_STUDYING,          // 正常学习中：绿灯常亮
    RGB_WARN_IN_SEAT,      // 在座护眼/坐姿提醒：青蓝灯柔和慢闪
    RGB_AWAY_TIMER,        // 暂离保留：黄灯 1Hz 慢闪
    RGB_OCCUPY_ALERT,      // 疑似长期占座：红灯 4Hz 快闪
    RGB_FAULT              // 传感器断线/遮挡故障：紫灯 4Hz 快闪
};

// 初始化灯珠（开机先熄灭）
void rgbInit();

// 直接设置 RGB 亮度（0~255，默认内部限制亮度不刺眼）
void rgbSetColor(uint8_t r, uint8_t g, uint8_t b);

// 非阻塞刷新灯效，在 loop() 中每次调用即可，不会使用 delay() 阻塞采样
void rgbUpdate(RgbPattern pattern);

// 模式切换/开机确认：白灯短闪 2 次（仅用于瞬时反馈，耗时约 360ms）
void rgbFlashWhiteTwice();

// 返回灯效中文名（方便串口打印）
const char* rgbPatternName(RgbPattern pattern);

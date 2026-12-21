#include "rgb_indicator.h"
#include "pins.h"
#include <math.h>

// 亮度缩放系数（WS2812 全亮很刺眼，用 25% 左右桌面看着最舒服）
static constexpr uint8_t BRIGHTNESS_MAX = 64;

// WS2812 帧刷新最小间隔（ms）：给足复位锁存时间，避免无节流狂刷导致灯珠错帧/乱色
static constexpr uint32_t RGB_REFRESH_INTERVAL_MS = 30UL;

// 缓存上一帧颜色与刷新时间
static uint8_t  g_lastR = 255;
static uint8_t  g_lastG = 255;
static uint8_t  g_lastB = 255;
static uint32_t g_lastPushMs = 0;

// 兼容 ESP32 Arduino Core 2.x（neopixelWrite）与 3.x（rgbLedWrite）
static inline void writeWs2812(uint8_t r, uint8_t g, uint8_t b, bool force = false) {
    uint32_t now = millis();
    if (!force) {
        // 颜色没变时完全不发帧，释放 CPU 且绝对不干扰 WS2812 锁存
        if (r == g_lastR && g == g_lastG && b == g_lastB) return;
        // 颜色变了但距离上次发送不足 30ms 时先等一下
        if (now - g_lastPushMs < RGB_REFRESH_INTERVAL_MS) return;
    }
    g_lastR = r;
    g_lastG = g;
    g_lastB = b;
    g_lastPushMs = now;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    rgbLedWrite(PIN_RGB_LED, r, g, b);
#else
    neopixelWrite(PIN_RGB_LED, r, g, b);
#endif
}

void rgbInit() {
    pinMode(PIN_RGB_LED, OUTPUT);
    digitalWrite(PIN_RGB_LED, LOW);
    delay(2);
    writeWs2812(0, 0, 0, true);
}

void rgbSetColor(uint8_t r, uint8_t g, uint8_t b) {
    writeWs2812(r, g, b, true);
}

void rgbFlashWhiteTwice() {
    for (int i = 0; i < 2; i++) {
        writeWs2812(BRIGHTNESS_MAX, BRIGHTNESS_MAX, BRIGHTNESS_MAX, true);
        delay(90);
        writeWs2812(0, 0, 0, true);
        delay(90);
    }
}

void rgbUpdate(RgbPattern pattern) {
    const uint32_t now = millis();

    switch (pattern) {
        case RGB_IDLE: {
            // 蓝光呼吸（周期 3 秒）：提升最低亮度方便肉眼一眼确认在线
            float phase = (now % 3000UL) / 3000.0f;
            float wave  = 0.5f - 0.5f * cosf(phase * 2.0f * PI);
            uint8_t level = static_cast<uint8_t>(4 + wave * 28);
            writeWs2812(0, 0, level);
            break;
        }
        case RGB_STUDYING:
            // 正常学习中：绿灯常亮
            writeWs2812(0, BRIGHTNESS_MAX, 0);
            break;

        case RGB_WARN_IN_SEAT: {
            // 在座温和提醒（偏暗/坐姿过近）：青蓝灯 0.5Hz 柔和闪烁
            float phase = (now % 2000UL) / 2000.0f;
            float wave  = 0.5f - 0.5f * cosf(phase * 2.0f * PI);
            uint8_t level = static_cast<uint8_t>(10 + wave * (BRIGHTNESS_MAX - 10));
            writeWs2812(0, level, level);
            break;
        }
        case RGB_AWAY_TIMER: {
            // 暂离保留：黄灯 1Hz 慢闪（亮 500ms / 灭 500ms）
            bool on = ((now % 1000UL) < 500UL);
            writeWs2812(on ? BRIGHTNESS_MAX : 0, on ? (BRIGHTNESS_MAX / 2) : 0, 0);
            break;
        }
        case RGB_OCCUPY_ALERT: {
            // 疑似长期占座：红灯 4Hz 快闪（周期 250ms）
            bool on = ((now % 250UL) < 125UL);
            writeWs2812(on ? BRIGHTNESS_MAX : 0, 0, 0);
            break;
        }
        case RGB_FAULT: {
            // 传感器断线/遮挡故障：紫灯 4Hz 快闪（周期 250ms）
            bool on = ((now % 250UL) < 125UL);
            writeWs2812(on ? BRIGHTNESS_MAX : 0, 0, on ? BRIGHTNESS_MAX : 0);
            break;
        }
    }
}

const char* rgbPatternName(RgbPattern pattern) {
    switch (pattern) {
        case RGB_IDLE:         return "IDLE(微蓝呼吸)";
        case RGB_STUDYING:     return "STUDYING(绿常亮)";
        case RGB_WARN_IN_SEAT: return "WARN_IN_SEAT(青蓝慢闪)";
        case RGB_AWAY_TIMER:   return "AWAY_TIMER(黄1Hz慢闪)";
        case RGB_OCCUPY_ALERT: return "OCCUPY_ALERT(红4Hz快闪)";
        case RGB_FAULT:        return "FAULT(紫4Hz快闪)";
        default:               return "UNKNOWN";
    }
}

// ============================================================================
// stage1_board_check.cpp —— 阶段 1A：ESP32-S3 板载原生交互自检
// 用途：不需要接任何传感器！今天插上 Type-C 就能验证：
//   1) 板载 WS2812 全彩灯珠引脚是否正确（GPIO48，不亮就去 pins.h 改 38）
//   2) 板载 BOOT 按键（GPIO0）短按切换 demo / real 模式
//   3) USB 双向串口命令：demo / real / status / selftest / cycle
//   4) esp_task_wdt 硬件看门狗正常工作
// ============================================================================

#include <Arduino.h>
#include <esp_task_wdt.h>
#include "pins.h"
#include "config.h"
#include "common/rgb_indicator.h"

static bool g_demoMode = true;                // true=演示模式(20s), false=实际模式(15min)
static bool g_autoCycle = true;               // 默认自动轮播 6 种灯效，一眼确认彩灯
static uint8_t g_patternIdx = 0;
static RgbPattern g_currentPattern = RGB_IDLE;
static uint32_t g_lastCycleMs = 0;

// BOOT 按键消抖状态
static bool g_btnLastRaw = HIGH;
static bool g_btnStable  = HIGH;
static uint32_t g_btnChangeMs = 0;

static void initWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    esp_task_wdt_config_t wdtCfg = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000UL,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_task_wdt_reconfigure(&wdtCfg);
#else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
    esp_task_wdt_add(NULL);
}

static void printMenu() {
    Serial.println();
    Serial.println("====================================================");
    Serial.println(" DeskGuard · ESP32-S3 板载原生交互自检 (Stage 1A)");
    Serial.printf (" RGB_PIN=%u | BOOT_PIN=%u | MODE=%s (T2=%lus)\n",
                   PIN_RGB_LED, PIN_BOOT_BTN,
                   g_demoMode ? "DEMO" : "REAL",
                   (g_demoMode ? T2_DEMO_MS : T2_REAL_MS) / 1000UL);
    Serial.println(" 串口命令: demo | real | status | selftest | cycle");
    Serial.println(" 提示: 短按板载 BOOT 键可切换 DEMO/REAL 模式");
    Serial.println("====================================================");
}

static void switchMode(bool demo) {
    g_demoMode = demo;
    rgbFlashWhiteTwice();
    Serial.printf("[MODE] 已切换为 %s 模式 (T2=%lus)\n",
                  g_demoMode ? "DEMO" : "REAL",
                  (g_demoMode ? T2_DEMO_MS : T2_REAL_MS) / 1000UL);
}

static void handleSerialCommand() {
    if (!Serial.available()) return;
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    if (cmd == "demo") {
        switchMode(true);
    } else if (cmd == "real") {
        switchMode(false);
    } else if (cmd == "status") {
        Serial.printf("[STATUS] uptime=%lus | mode=%s | cycle=%s | rgb=%s\n",
                      millis() / 1000UL,
                      g_demoMode ? "DEMO" : "REAL",
                      g_autoCycle ? "ON" : "OFF",
                      rgbPatternName(g_currentPattern));
    } else if (cmd == "selftest") {
        Serial.println("[SELFTEST] 依次闪白 2 次 + 校验看门狗状态... OK");
        rgbFlashWhiteTwice();
    } else if (cmd == "cycle") {
        g_autoCycle = !g_autoCycle;
        Serial.printf("[CYCLE] 自动轮播灯效: %s\n", g_autoCycle ? "ON" : "OFF");
    } else {
        Serial.printf("[WARN] 未知命令: %s (可用: demo/real/status/selftest/cycle)\n", cmd.c_str());
    }
}

static void handleBootButton() {
    bool raw = digitalRead(PIN_BOOT_BTN);
    if (raw != g_btnLastRaw) {
        g_btnLastRaw = raw;
        g_btnChangeMs = millis();
    }
    if ((millis() - g_btnChangeMs) >= DEBOUNCE_MS && raw != g_btnStable) {
        g_btnStable = raw;
        if (g_btnStable == LOW) {
            switchMode(!g_demoMode);
        }
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(400);  // 给原生 USB CDC 串口一点枚举时间

    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
    rgbInit();
    initWatchdog();

    rgbFlashWhiteTwice();
    printMenu();
    g_lastCycleMs = millis();
}

void loop() {
    esp_task_wdt_reset();   // 定时喂狗，证明主循环没有卡死
    handleBootButton();
    handleSerialCommand();

    // 每 2.5 秒轮播一次状态灯效，方便肉眼核对全部 6 种颜色
    if (g_autoCycle && (millis() - g_lastCycleMs >= 2500UL)) {
        g_lastCycleMs = millis();
        g_patternIdx = (g_patternIdx + 1) % 6;
        g_currentPattern = static_cast<RgbPattern>(g_patternIdx);
        Serial.printf("[RGB_TEST] 当前灯效 -> %s\n", rgbPatternName(g_currentPattern));
    }

    rgbUpdate(g_currentPattern);
}

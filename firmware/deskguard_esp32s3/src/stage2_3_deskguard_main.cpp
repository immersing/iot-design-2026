// ============================================================================
// stage2_3_deskguard_main.cpp —— DeskGuard 主程序骨架（阶段 2 + 阶段 3）
// 架构分层（答辩抽问时按这 4 层讲，条理最清晰）：
//   第 1 层：硬件初始化与开机自检（WS2812 / BOOT / USB / Wire / ADC / TWDT）
//   第 2 层：三路传感器读取与异常检测（CB01 / JS01 / GM01）
//   第 3 层：有限状态机 FSM（IDLE / STUDYING / AWAY_TIMER / OCCUPY_ALERT / FAULT_DEGRADED）
//   第 4 层：非阻塞反馈与交互（WS2812 RGB 彩灯 + BOOT 按键 + USB 双向命令）
//
// ⚠️ TODO 清单（周二/周三领到硬件后按顺序完成）：
//   1) 根据 stage1_sensor_tests 扫出的 JS01 实际芯片型号，补全 accelInit() / readAccelG()
//   2) 在实验室实测静止底噪、翻书微动、拍桌冲击与灯光数值，修改 include/config.h 阈值
//   3) 根据实测现象把所有参数与薄弱环节诚实写入 docs/03-功能说明-第2组.md
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <esp_task_wdt.h>
#include "pins.h"
#include "config.h"
#include "common/rgb_indicator.h"

// ---------- 系统主状态枚举（与方案书及 Word 报告完全一致） ----------
enum SystemState : uint8_t {
    STATE_IDLE = 0,          // 空闲（座位前方无物）
    STATE_STUDYING,          // 正常学习中（有物且有微动）
    STATE_AWAY_TIMER,        // 暂离保留（有物但持续静止，倒计时中）
    STATE_OCCUPY_ALERT,      // 疑似长期占座（暂离倒计时超时）
    STATE_FAULT_DEGRADED     // 传感器断线/遮挡故障降级态（不死机，可自恢复）
};

static const char* stateName(SystemState st) {
    switch (st) {
        case STATE_IDLE:           return "IDLE";
        case STATE_STUDYING:       return "STUDYING";
        case STATE_AWAY_TIMER:     return "AWAY_TIMER";
        case STATE_OCCUPY_ALERT:   return "OCCUPY_ALERT";
        case STATE_FAULT_DEGRADED: return "FAULT_DEGRADED";
        default:                   return "UNKNOWN";
    }
}

// ---------- 运行时状态与故障计数 ----------
static SystemState g_state = STATE_IDLE;
static bool g_demoMode = true;           // true=演示模式(20s), false=实际模式(15min)

// 传感器最新值
static float g_distCm   = 150.0f;
static float g_vibG     = 0.0f;
static int   g_lightRaw = 2000;

// 故障标志与连续计数（K=5 进故障，M=3 恢复，防止单次毛刺误报）
static uint8_t g_cbErrCnt = 0, g_cbOkCnt = 0;
static uint8_t g_jsErrCnt = 0, g_jsOkCnt = 0;
static uint8_t g_gmErrCnt = 0, g_gmOkCnt = 0;
static bool g_cbFault = false, g_cbBlocked = false;
static bool g_jsFault = false;
static bool g_gmFault = false;
static uint32_t g_cbBlockStartMs = 0;

// 状态计时锚点
static uint32_t g_lastSampleMs    = 0;
static uint32_t g_lastReportMs    = 0;
static uint32_t g_lastMotionMs    = 0;
static uint32_t g_awayStartMs     = 0;
static uint32_t g_emptyStartMs    = 0;
static uint32_t g_postureStartMs  = 0;

// 在座提醒标志
static bool g_warnLight   = false;
static bool g_warnPosture = false;

// JS01 占位地址（周二运行 stage1_sensor_tests 后按实测填入）
static uint8_t g_jsAddr = 0x53;

// BOOT 按键消抖
static bool g_btnLastRaw = HIGH;
static bool g_btnStable  = HIGH;
static uint32_t g_btnChangeMs = 0;

// ---------- 第 1 层：看门狗与开机自检 ----------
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

static bool accelInit() {
    // TODO: 周二用 stage1_sensor_tests 确定 JS01 实际型号后，这里写入唤醒/量程寄存器
    Wire.beginTransmission(g_jsAddr);
    return (Wire.endTransmission() == 0);
}

// ---------- 第 2 层：传感器读取与异常检测 ----------
static bool readUltrasonic(float& outCm) {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);

    uint32_t dur = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
    if (dur == 0) return false;  // 超时或拔线

    float cm = dur / 58.3f;
    if (cm <= 0.0f || cm > DIST_MAX_VALID_CM) return false;
    outCm = cm;
    return true;
}

static bool readAccelVibration(float& outVibG) {
    // 先做 I2C 在线探测（配合 Wire.setTimeOut 防拔线卡死）
    Wire.beginTransmission(g_jsAddr);
    if (Wire.endTransmission() != 0) return false;

    // TODO: 按 JS01 实际芯片读取 ax, ay, az（单位 g），然后计算去重力偏差：
    //   float mag = sqrtf(ax * ax + ay * ay + az * az);
    //   outVibG = fabsf(mag - 1.0f);
    // 下面暂用 0.0f 占位，确保骨架可直接编译；接真机前请务必补全！
    float ax = 0.0f, ay = 0.0f, az = 1.0f;
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    outVibG = fabsf(mag - 1.0f);
    return true;
}

static bool readLight(int& outRaw) {
    int raw = analogRead(PIN_LIGHT_AO);
    if (raw <= LIGHT_STUCK_LOW || raw >= LIGHT_STUCK_HIGH) {
        return false;  // 连续极值卡死，疑似断线或短路
    }
    outRaw = raw;
    return true;
}

static void sampleAllSensors(uint32_t now) {
    // 1) 采样 CB01 超声波
    float cm = 0.0f;
    if (readUltrasonic(cm)) {
        g_distCm = cm;
        g_cbErrCnt = 0;
        if (g_cbFault && ++g_cbOkCnt >= RECOVER_COUNT_TH) {
            g_cbFault = false;
            Serial.println("[RECOVERED] CB01 超声波恢复正常");
        }
        // 近距离遮挡检测（< 5cm 持续 5 秒）
        if (g_distCm < DIST_BLOCKED_CM) {
            if (g_cbBlockStartMs == 0) g_cbBlockStartMs = now;
            if (!g_cbBlocked && (now - g_cbBlockStartMs >= BLOCKED_HOLD_MS)) {
                g_cbBlocked = true;
                Serial.println("ERR_CB01_BLOCKED");
            }
        } else {
            g_cbBlockStartMs = 0;
            if (g_cbBlocked && g_distCm > DIST_UNBLOCK_CM) {
                g_cbBlocked = false;
                Serial.println("[RECOVERED] CB01 遮挡已解除");
            }
        }
    } else {
        g_cbOkCnt = 0;
        if (!g_cbFault && ++g_cbErrCnt >= FAULT_COUNT_TH) {
            g_cbFault = true;
            Serial.println("ERR_CB01_TIMEOUT");
        }
    }

    // 2) 采样 JS01 三轴加速度微动能量
    float vib = 0.0f;
    if (readAccelVibration(vib)) {
        g_jsErrCnt = 0;
        if (g_jsFault && ++g_jsOkCnt >= RECOVER_COUNT_TH) {
            g_jsFault = false;
            Serial.println("[RECOVERED] JS01 三轴传感器恢复正常");
        }
        if (vib > VIB_SHOCK_TH) {
            // 猛拍桌子等高能量尖峰：滤波丢弃，不引起状态误跳
            Serial.println("[WARN] SHOCK_FILTERED");
        } else {
            g_vibG = vib;
            if (g_vibG >= VIB_ACT_TH) {
                g_lastMotionMs = now;
            }
        }
    } else {
        g_jsOkCnt = 0;
        if (!g_jsFault && ++g_jsErrCnt >= FAULT_COUNT_TH) {
            g_jsFault = true;
            Serial.println("ERR_JS01_NACK");
        }
    }

    // 3) 采样 GM01 光敏传感器
    int light = 0;
    if (readLight(light)) {
        g_lightRaw = light;
        g_gmErrCnt = 0;
        if (g_gmFault && ++g_gmOkCnt >= RECOVER_COUNT_TH) {
            g_gmFault = false;
            Serial.println("[RECOVERED] GM01 光敏传感器恢复正常");
        }
        if (g_lightRaw > LIGHT_GLARE_TH) {
            Serial.println("[WARN] LIGHT_GLARE");
        }
    } else {
        g_gmOkCnt = 0;
        if (!g_gmFault && ++g_gmErrCnt >= FAULT_COUNT_TH) {
            g_gmFault = true;
            Serial.println("ERR_GM01_FAULT");
        }
    }
}

// ---------- 第 3 层：有限状态机 FSM ----------
static void updateFsm(uint32_t now) {
    // 任意核心传感器断线或 CB01 持续遮挡 => 故障降级态（主循环不死机）
    bool anyFault = (g_cbFault || g_cbBlocked || g_jsFault || g_gmFault);
    if (anyFault) {
        g_state = STATE_FAULT_DEGRADED;
        g_warnLight = false;
        g_warnPosture = false;
        return;
    }

    // 刚从故障态恢复时回到 IDLE 重新判定
    if (g_state == STATE_FAULT_DEGRADED) {
        g_state = STATE_IDLE;
        g_emptyStartMs = 0;
        Serial.println("RECOVERED");
    }

    bool hasObject = (g_distCm <= DIST_EMPTY_CM);
    bool recentAct = ((now - g_lastMotionMs) < T1_STILL_TO_AWAY_MS);
    uint32_t t2Ms  = g_demoMode ? T2_DEMO_MS : T2_REAL_MS;

    if (!hasObject) {
        if (g_emptyStartMs == 0) g_emptyStartMs = now;
        if (now - g_emptyStartMs >= EMPTY_CONFIRM_MS) {
            g_state = STATE_IDLE;
            g_warnLight = false;
            g_warnPosture = false;
        }
        return;
    }
    g_emptyStartMs = 0;

    switch (g_state) {
        case STATE_IDLE:
            g_state = recentAct ? STATE_STUDYING : STATE_AWAY_TIMER;
            if (g_state == STATE_AWAY_TIMER) g_awayStartMs = now;
            break;

        case STATE_STUDYING:
            if (!recentAct) {
                g_state = STATE_AWAY_TIMER;
                g_awayStartMs = now;
                g_warnLight = false;
                g_warnPosture = false;
            } else {
                // 在座温和提醒：偏暗 / 趴桌过近
                g_warnLight = (g_lightRaw < LIGHT_LOW_TH);
                if (g_distCm < DIST_POSTURE_CM) {
                    if (g_postureStartMs == 0) g_postureStartMs = now;
                    g_warnPosture = (now - g_postureStartMs >= POSTURE_HOLD_MS);
                } else {
                    g_postureStartMs = 0;
                    g_warnPosture = false;
                }
            }
            break;

        case STATE_AWAY_TIMER:
            if (recentAct) {
                g_state = STATE_STUDYING;
            } else if (now - g_awayStartMs >= t2Ms) {
                g_state = STATE_OCCUPY_ALERT;
            }
            break;

        case STATE_OCCUPY_ALERT:
            if (recentAct) {
                g_state = STATE_STUDYING;
            }
            break;

        default:
            g_state = STATE_IDLE;
            break;
    }
}

// ---------- 第 4 层：RGB 反馈与双向串口/按键交互 ----------
static RgbPattern selectRgbPattern() {
    switch (g_state) {
        case STATE_IDLE:           return RGB_IDLE;
        case STATE_STUDYING:       return (g_warnLight || g_warnPosture) ? RGB_WARN_IN_SEAT : RGB_STUDYING;
        case STATE_AWAY_TIMER:     return RGB_AWAY_TIMER;
        case STATE_OCCUPY_ALERT:   return RGB_OCCUPY_ALERT;
        case STATE_FAULT_DEGRADED: return RGB_FAULT;
        default:                   return RGB_IDLE;
    }
}

static void printStatus(uint32_t now) {
    Serial.printf("[%s] dist=%.1fcm | vib=%.3fg | light=%d | mode=%s",
                  stateName(g_state), g_distCm, g_vibG, g_lightRaw,
                  g_demoMode ? "DEMO" : "REAL");
    if (g_state == STATE_AWAY_TIMER) {
        uint32_t t2Ms = g_demoMode ? T2_DEMO_MS : T2_REAL_MS;
        uint32_t elapsed = now - g_awayStartMs;
        uint32_t remainSec = (elapsed < t2Ms) ? ((t2Ms - elapsed) / 1000UL) : 0;
        Serial.printf(" | remain=%lus", static_cast<unsigned long>(remainSec));
    }
    if (g_warnLight)   Serial.print(" | WARN_LIGHT");
    if (g_warnPosture) Serial.print(" | WARN_POSTURE");
    Serial.println();
}

static void switchMode(bool demo) {
    g_demoMode = demo;
    rgbFlashWhiteTwice();
    Serial.printf("[MODE] 切换为 %s 模式 (T2=%lus)\n",
                  g_demoMode ? "DEMO" : "REAL",
                  (g_demoMode ? T2_DEMO_MS : T2_REAL_MS) / 1000UL);
}

static void runSelfTest() {
    Serial.printf("[SELFTEST] CB01=%s | JS01=%s | GM01=%s\n",
                  g_cbFault ? "ERR" : (g_cbBlocked ? "BLOCKED" : "OK"),
                  g_jsFault ? "ERR" : "OK",
                  g_gmFault ? "ERR" : "OK");
    rgbFlashWhiteTwice();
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

static void handleSerialCommand(uint32_t now) {
    if (!Serial.available()) return;
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    if (cmd == "demo")          switchMode(true);
    else if (cmd == "real")     switchMode(false);
    else if (cmd == "status")   printStatus(now);
    else if (cmd == "selftest") runSelfTest();
    else Serial.println("[WARN] 未知命令，可用: demo | real | status | selftest");
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(400);

    rgbInit();
    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT);
    analogReadResolution(12);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    initWatchdog();
    rgbFlashWhiteTwice();

    Serial.println("\n=== DeskGuard 主程序骨架启动 (ESP32-S3) ===");
    Serial.printf("开机自检: JS01(0x%02X)=%s\n", g_jsAddr, accelInit() ? "OK" : "NOT_FOUND");
    g_lastMotionMs = millis();
}

void loop() {
    const uint32_t now = millis();
    esp_task_wdt_reset();

    handleBootButton();
    handleSerialCommand(now);

    if (now - g_lastSampleMs >= SAMPLE_INTERVAL_MS) {
        g_lastSampleMs = now;
        sampleAllSensors(now);
        updateFsm(now);
    }

    if (now - g_lastReportMs >= REPORT_INTERVAL_MS) {
        g_lastReportMs = now;
        printStatus(now);
    }

    rgbUpdate(selectRgbPattern());
}

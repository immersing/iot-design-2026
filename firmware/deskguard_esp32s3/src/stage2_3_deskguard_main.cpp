// ============================================================================
// stage2_3_deskguard_main.cpp —— DeskGuard 主程序（阶段 2 + 阶段 3 本地闭环）
// 已适配当前实机硬件：
//   - JS01 (MMA8451 @ 0x1C/0x1D)：实时三轴 (ax,ay,az) + 去重力微动能量 vib
//   - GM01 (GPIO6)：光敏开关量/照度判断低光提醒 (WARN_LIGHT)
//   - ZY01 (GPIO7)：20ms 噪音峰峰值采样
//   - AHT20 (0x38)：微环境温湿度（每 2s 采样一次，非阻塞）
//   - CB01/CS01：未接或禁用时自动按“桌面有物”演练 FSM，不会卡在断线紫灯
//   - JS01 拔线时立刻切入 FAULT_DEGRADED（紫灯 4Hz 快闪 + ERR_JS01_NACK），插回自动恢复
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <esp_task_wdt.h>
#include "pins.h"
#include "config.h"
#include "common/rgb_indicator.h"

enum SystemState : uint8_t {
    STATE_IDLE = 0,
    STATE_STUDYING,
    STATE_AWAY_TIMER,
    STATE_OCCUPY_ALERT,
    STATE_FAULT_DEGRADED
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

// ---------- 运行时状态 ----------
static SystemState g_state = STATE_AWAY_TIMER;
static bool g_demoMode = false;  // 默认开机实际模式：暂离保留 10 分钟（可用 BOOT 或串口 demo 切 20s 演示）

// 若当前尚未接入超声波/反射式红外，设为 false 时不报 CB01 断线并默认视为“桌面有物”演练状态机
// 接上有效占位传感器后可随时改成 true（或串口输入 us on / us off 切换）
static bool g_useUltrasonic = false;
static float g_distEmptyCm  = DIST_EMPTY_CM;  // 可通过串口 thresh <cm> 与 Web 阈值滑条实时同步
static int   g_lightGlareTh = 120;            // 可通过串口 lth <glare> <dark> 与 Web 校光按钮同步
static int   g_lightDarkTh  = LIGHT_DARK_INV_TH;
static uint32_t g_lWinSum = 0, g_lWinCnt = 0;

static float g_distCm   = -1.0f;
static float g_ax = 0.0f, g_ay = 0.0f, g_az = -1.0f;
static float g_vibG     = 0.0f;
static int   g_lightRaw = 3500;
static int   g_noiseP2P = 0;
static int   g_noiseMin = 4095, g_noiseMax = 0, g_noiseAvg = 0;
static int   g_nWinMin = 4095, g_nWinMax = 0;
static uint32_t g_nWinSum = 0, g_nWinCnt = 0;
static float g_tempC    = 0.0f;
static float g_humPct   = 0.0f;
static bool  g_hasAHT20 = false;
static bool  g_hasZigbeeUs = false;      // 是否收到 CC2530 串口发来的 US:xx.xcm
static uint32_t g_lastZbUsMs = 0;        // 最近一次收到 ZigBee 超声波帧的时间
static uint32_t g_zbByteCnt  = 0;        // 累计收到 Serial1 字节数（排查接线用）
static String g_zbLineBuf = "";
static String g_zbLastLine = "";
static uint8_t g_zbHex[16];
static uint8_t g_zbHexIdx = 0;

// 故障标志与防抖计数
static uint8_t g_cbErrCnt = 0, g_cbOkCnt = 0;
static uint8_t g_jsErrCnt = 0, g_jsOkCnt = 0;
static uint8_t g_jsStuckCnt = 0, g_jsMoveCnt = 0;
static uint8_t g_zbOkCnt = 0;
static uint8_t g_gmErrCnt = 0, g_gmOkCnt = 0;
static uint8_t g_glareCnt = 0, g_glareOkCnt = 0;
static uint8_t g_zyErrCnt = 0, g_zyOkCnt = 0;
static uint8_t g_ahtErrCnt = 0, g_ahtOkCnt = 0;

static bool g_cbFault = false, g_cbBlocked = false;
static bool g_zbLinkLost = false;
static bool g_jsFault = false, g_jsStuck = false;
static bool g_gmStuck = false, g_gmGlare = false;
static bool g_zyStuck = false;
static uint32_t g_shockHoldUntilMs = 0;
static bool g_ahtFault = false, g_ahtRange = false, g_envBreath = false;

static float g_prevAx = 99.0f, g_prevAy = 99.0f, g_prevAz = 99.0f;
static uint32_t g_cbBlockStartMs = 0;
static uint32_t g_bootMs = 0;

// 计时锚点
static uint32_t g_lastSampleMs   = 0;
static uint32_t g_lastReportMs   = 0;
static uint32_t g_lastAhtMs      = 0;
static uint32_t g_lastMotionMs   = 0;
static uint32_t g_awayStartMs    = 0;
static uint32_t g_emptyStartMs   = 0;
static uint32_t g_postureStartMs = 0;

static bool g_warnLight   = false;
static bool g_warnPosture = false;

// JS01 (MMA8451) 动态探测到的 I2C 地址（默认 0x1C）
static uint8_t g_jsAddr = 0x1C;

// BOOT 按键消抖
static bool g_btnLastRaw = HIGH;
static bool g_btnStable  = HIGH;
static uint32_t g_btnChangeMs = 0;

// ---------- 第 1 层：看门狗与外设初始化 ----------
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

static bool readI2CReg(uint8_t addr, uint8_t reg, uint8_t& val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<int>(addr), 1) != 1) return false;
    val = Wire.read();
    return true;
}

static bool accelInit() {
    for (uint8_t addr : { uint8_t(0x1C), uint8_t(0x1D) }) {
        uint8_t id = 0;
        if (readI2CReg(addr, 0x0D, id) && (id == 0x1A || id == 0x2A)) {
            g_jsAddr = addr;
            // 唤醒 MMA8451/8452 进入 Active 模式（CTRL_REG1 0x2A = 0x01）
            Wire.beginTransmission(g_jsAddr);
            Wire.write(0x2A);
            Wire.write(0x01);
            return (Wire.endTransmission() == 0);
        }
    }
    return false;
}

static void initAHT20() {
    Wire.beginTransmission(0x38);
    if (Wire.endTransmission() == 0) {
        g_hasAHT20 = true;
        delay(20);
        Wire.beginTransmission(0x38);
        Wire.write(0xBE);
        Wire.write(0x08);
        Wire.write(0x00);
        Wire.endTransmission();
    }
}

// ---------- 第 2 层：传感器读取与异常检测 ----------
static bool readUltrasonic(float& outCm) {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);

    uint32_t dur = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
    if (dur == 0) return false;
    float cm = dur / 58.3f;
    if (cm <= 0.0f || cm > DIST_MAX_VALID_CM) return false;
    outCm = cm;
    return true;
}

static bool readAccelMMA8451(float& outVibG) {
    // 1) 定期校验器件是否在线及 ID 是否合法（防止拔线或假死）
    uint8_t id = 0;
    if (!readI2CReg(g_jsAddr, 0x0D, id) || (id != 0x1A && id != 0x2A)) {
        return false;
    }

    // 2) 若芯片断电重插过，确保处于 Active 模式（bit0 == 1）
    uint8_t ctrl1 = 0;
    if (readI2CReg(g_jsAddr, 0x2A, ctrl1) && (ctrl1 & 0x01) == 0) {
        Wire.beginTransmission(g_jsAddr);
        Wire.write(0x2A);
        Wire.write(0x01);
        Wire.endTransmission();
    }

    // 3) 读取 6 字节三轴数据
    Wire.beginTransmission(g_jsAddr);
    Wire.write(0x01);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<int>(g_jsAddr), 6) != 6) return false;

    uint8_t d[6];
    for (int i = 0; i < 6; i++) d[i] = Wire.read();

    int16_t rx = static_cast<int16_t>((d[0] << 8) | d[1]) >> 2;
    int16_t ry = static_cast<int16_t>((d[2] << 8) | d[3]) >> 2;
    int16_t rz = static_cast<int16_t>((d[4] << 8) | d[5]) >> 2;

    g_ax = rx / 4096.0f;
    g_ay = ry / 4096.0f;
    g_az = rz / 4096.0f;

    float mag = sqrtf(g_ax * g_ax + g_ay * g_ay + g_az * g_az);
    outVibG = fabsf(mag - 1.0f);
    return true;
}

static void sampleNoiseWindow() {
    uint32_t t0 = millis();
    while (millis() - t0 < 20UL) {
        int v = analogRead(PIN_NOISE_AO);
        if (v < g_nWinMin) g_nWinMin = v;
        if (v > g_nWinMax) g_nWinMax = v;
        g_nWinSum += static_cast<uint32_t>(v);
        g_nWinCnt++;
    }
    if (g_nWinCnt > 0) {
        g_noiseMin = g_nWinMin;
        g_noiseMax = g_nWinMax;
        g_noiseAvg = static_cast<int>(g_nWinSum / g_nWinCnt);
        g_noiseP2P = (g_nWinMax >= g_nWinMin) ? (g_nWinMax - g_nWinMin) : 0;
    }
}

static void resetNoiseWindow() {
    g_nWinMin = 4095;
    g_nWinMax = 0;
    g_nWinSum = 0;
    g_nWinCnt = 0;
}

static void readAHT20BlockingShort() {
    if (!g_hasAHT20) {
        initAHT20();
        if (!g_hasAHT20) {
            if (!g_ahtFault && ++g_ahtErrCnt >= 3) {
                g_ahtFault = true;
                Serial.println("[FAULT] ERR_AHT20_NACK 温湿度传感器未检测到");
            }
            return;
        }
    }
    Wire.beginTransmission(0x38);
    Wire.write(0xAC);
    Wire.write(0x33);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) {
        g_ahtOkCnt = 0;
        if (!g_ahtFault && ++g_ahtErrCnt >= 3) {
            g_ahtFault = true;
            g_tempC = -999.0f;
            g_humPct = -1.0f;
            Serial.println("[FAULT] ERR_AHT20_NACK 温湿度 I2C 通信失败");
        }
        return;
    }
    delay(75);
    if (Wire.requestFrom(0x38, 7) < 6) {
        g_ahtOkCnt = 0;
        if (!g_ahtFault && ++g_ahtErrCnt >= 3) {
            g_ahtFault = true;
            g_tempC = -999.0f;
            g_humPct = -1.0f;
            Serial.println("[FAULT] ERR_AHT20_NACK 温湿度读取字节不足");
        }
        return;
    }
    uint8_t buf[7] = {0};
    for (int i = 0; i < 7 && Wire.available(); i++) buf[i] = Wire.read();
    if (buf[0] & 0x80) {
        g_ahtOkCnt = 0;
        if (!g_ahtFault && ++g_ahtErrCnt >= 3) {
            g_ahtFault = true;
            Serial.println("[FAULT] ERR_AHT20_NACK 温湿度忙位卡死");
        }
        return;
    }

    uint32_t rawHum = (static_cast<uint32_t>(buf[1]) << 12) |
                      (static_cast<uint32_t>(buf[2]) << 4) |
                      ((buf[3] & 0xF0) >> 4);
    uint32_t rawTmp = (static_cast<uint32_t>(buf[3] & 0x0F) << 16) |
                      (static_cast<uint32_t>(buf[4]) << 8) |
                      buf[5];
    float h = (rawHum * 100.0f) / 1048576.0f;
    float t = (rawTmp * 200.0f) / 1048576.0f - 50.0f;

    if (t < -10.0f || t > 60.0f || h <= 0.1f || h > 100.0f) {
        if (!g_ahtRange) {
            g_ahtRange = true;
            Serial.printf("[FAULT] ERR_AHT20_RANGE 读数超量程 T=%.1fC H=%.1f%%\n", t, h);
        }
        return;
    }

    g_tempC = t;
    g_humPct = h;
    g_ahtErrCnt = 0;
    if (g_ahtRange) {
        g_ahtRange = false;
        Serial.println("[RECOVERED] AHT20 读数恢复正常量程");
    }
    if (g_ahtFault && ++g_ahtOkCnt >= 2) {
        g_ahtFault = false;
        Serial.println("[RECOVERED] AHT20 温湿度通信恢复正常");
    }

    // 哈气升温/增湿检测（依据 12-25 实测基线 24.2°C/60.4%、哈气 24.6°C/68.2% 标定）
    if (!g_envBreath && (t >= 26.0f || h >= 66.0f)) {
        g_envBreath = true;
        Serial.printf("[WARN] WARN_ENV_BREATH 检测到哈气升温/增湿 (T=%.1fC H=%.1f%%)\n", t, h);
    } else if (g_envBreath && (t < 25.2f && h < 63.0f)) {
        g_envBreath = false;
        Serial.printf("[RECOVERED] 温湿度回落正常 (T=%.1fC H=%.1f%%)\n", t, h);
    }
}

// 从 Serial1 (GPIO18=RX) 非阻塞读取 CC2530 发来的 US:xx.xcm(yyyyus)
static void pollZigbeeUltrasonic(uint32_t now) {
    while (Serial1.available()) {
        char c = static_cast<char>(Serial1.read());
        g_zbByteCnt++;
        g_zbHex[g_zbHexIdx++ & 0x0F] = static_cast<uint8_t>(c);
        if (c == '\r') continue;
        if (c == '\n') {
            g_zbLineBuf.trim();
            g_zbLastLine = g_zbLineBuf;
            if (g_zbLineBuf.startsWith("US:")) {
                int cmIdx = g_zbLineBuf.indexOf("cm");
                if (cmIdx > 3) {
                    float val = g_zbLineBuf.substring(3, cmIdx).toFloat();
                    g_distCm = val;
                    g_lastZbUsMs = now;
                    g_hasZigbeeUs = true;

                    // 1) ZigBee 链路恢复计数
                    if (g_zbLinkLost && ++g_zbOkCnt >= RECOVER_COUNT_TH) {
                        g_zbLinkLost = false;
                        Serial.println("[RECOVERED] CC2530 ZigBee(GPIO18) 链路恢复正常");
                    }

                    // 2) CS01 超声波持续超时帧 (-1.0cm) 检测与自动恢复
                    if (val < 0.0f) {
                        g_cbOkCnt = 0;
                        if (!g_cbFault && ++g_cbErrCnt >= FAULT_COUNT_TH) {
                            g_cbFault = true;
                            Serial.println("[FAULT] ERR_CS01_TIMEOUT CC2530 上报连续无回波");
                        }
                    } else if (val >= 2.0f && val <= DIST_MAX_VALID_CM) {
                        g_cbErrCnt = 0;
                        if (g_cbFault && ++g_cbOkCnt >= RECOVER_COUNT_TH) {
                            g_cbFault = false;
                            Serial.println("[RECOVERED] CS01 超声波测距恢复正常");
                        }
                    }
                }
            }
            g_zbLineBuf = "";
        } else if (g_zbLineBuf.length() < 48) {
            g_zbLineBuf += c;
        }
    }
    if (!g_useUltrasonic && (now - g_bootMs > 4000UL) && (now - g_lastZbUsMs > 2500UL)) {
        g_hasZigbeeUs = false;
        g_zbOkCnt = 0;
        if (!g_zbLinkLost) {
            g_zbLinkLost = true;
            Serial.println("[FAULT] ERR_ZB_LINK_LOST 超过 2.5s 未收到 CC2530(GPIO18) 数据");
        }
    }
}

static void sampleAllSensors(uint32_t now) {
    // 1) CB01/CS01：优先使用 ZigBee CC2530 UART 传回的实时距离；否则按 g_useUltrasonic 本地读
    if (g_hasZigbeeUs) {
        if (g_distCm >= 2.0f && g_distCm < DIST_BLOCKED_CM) {
            if (g_cbBlockStartMs == 0) g_cbBlockStartMs = now;
            if (!g_cbBlocked && (now - g_cbBlockStartMs >= BLOCKED_HOLD_MS)) {
                g_cbBlocked = true;
                Serial.println("[FAULT] ERR_CS01_BLOCKED 探头近距遮挡超过 5s");
            }
        } else {
            g_cbBlockStartMs = 0;
            if (g_cbBlocked && g_distCm > DIST_UNBLOCK_CM) {
                g_cbBlocked = false;
                Serial.println("[RECOVERED] CS01 遮挡解除");
            }
        }
    } else if (g_useUltrasonic) {
        float cm = 0.0f;
        if (readUltrasonic(cm)) {
            g_distCm = cm;
            g_cbErrCnt = 0;
            if (g_cbFault && ++g_cbOkCnt >= RECOVER_COUNT_TH) {
                g_cbFault = false;
                Serial.println("[RECOVERED] CS01 恢复正常");
            }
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
                    Serial.println("[RECOVERED] CS01 遮挡解除");
                }
            }
        } else {
            g_cbOkCnt = 0;
            if (!g_cbFault && ++g_cbErrCnt >= FAULT_COUNT_TH) {
                g_cbFault = true;
                Serial.println("ERR_CB01_TIMEOUT");
            }
        }
    } else {
        g_distCm = -1.0f;
        g_cbFault = false;
        g_cbBlocked = false;
    }

    // 2) JS01 MMA8451 三轴微动（拔线检测 + 数据冻结检测 + 自动恢复）
    float vib = 0.0f;
    if (readAccelMMA8451(vib)) {
        g_jsErrCnt = 0;
        if (g_jsFault && ++g_jsOkCnt >= RECOVER_COUNT_TH) {
            g_jsFault = false;
            Serial.println("[RECOVERED] JS01 恢复正常");
        }
        float diff = fabsf(g_ax - g_prevAx) + fabsf(g_ay - g_prevAy) + fabsf(g_az - g_prevAz);
        g_prevAx = g_ax; g_prevAy = g_ay; g_prevAz = g_az;
        if (diff < 0.0005f) {
            g_jsMoveCnt = 0;
            if (!g_jsStuck && ++g_jsStuckCnt >= 50) {
                g_jsStuck = true;
                Serial.println("[FAULT] ERR_JS01_STUCK 三轴读数连续 5s 冻结无变化");
            }
        } else {
            g_jsStuckCnt = 0;
            if (g_jsStuck && ++g_jsMoveCnt >= RECOVER_COUNT_TH) {
                g_jsStuck = false;
                Serial.println("[RECOVERED] JS01 三轴数据恢复波动");
            }
        }
        if (vib > VIB_SHOCK_TH) {
            g_vibG = vib;
            g_shockHoldUntilMs = now + 2000UL;
            Serial.printf("[WARN] SHOCK_FILTERED (vib=%.3fg)\n", vib);
        } else {
            g_vibG = vib;
            if (g_vibG >= VIB_ACT_TH) {
                g_lastMotionMs = now;
            }
        }
    } else {
        g_jsOkCnt = 0;
        accelInit();  // 断线插回时自动重新探测并唤醒 MMA8451
        if (!g_jsFault && ++g_jsErrCnt >= FAULT_COUNT_TH) {
            g_jsFault = true;
            Serial.println("[FAULT] ERR_JS01_NACK 三轴加速度 I2C 断线");
        }
    }

    // 3) GM01 光敏（使用 loop() 全 100ms 周期均值，彻底抵消教室灯 50Hz/100Hz 频闪；6 次=0.6s 防抖）
    if (g_lWinCnt > 0) {
        g_lightRaw = static_cast<int>(g_lWinSum / g_lWinCnt);
        g_lWinSum = 0;
        g_lWinCnt = 0;
    }
    int glareClr = g_lightGlareTh + 45;
    if (g_lightRaw <= g_lightGlareTh) {
        g_glareOkCnt = 0;
        g_gmErrCnt = 0;
        if (!g_gmGlare && ++g_glareCnt >= 6) {
            g_gmGlare = true;
            Serial.printf("[WARN] WARN_LIGHT_GLARE 检测到强光直射 (%d <= %d)\n", g_lightRaw, g_lightGlareTh);
        }
    } else if (g_lightRaw >= glareClr && g_lightRaw < LIGHT_STUCK_HIGH) {
        g_glareCnt = 0;
        g_gmErrCnt = 0;
        if (g_gmGlare && ++g_glareOkCnt >= 4) {
            g_gmGlare = false;
            Serial.println("[RECOVERED] GM01 强光直射解除");
        }
        if (g_gmStuck && ++g_gmOkCnt >= RECOVER_COUNT_TH) {
            g_gmStuck = false;
            Serial.println("[RECOVERED] GM01 光敏读数恢复正常");
        }
    } else if (g_lightRaw >= LIGHT_STUCK_HIGH) {
        g_gmOkCnt = 0;
        g_glareCnt = 0;
        if (!g_gmStuck && ++g_gmErrCnt >= 10) {
            g_gmStuck = true;
            Serial.printf("[FAULT] ERR_GM01_STUCK 光敏读数高位卡死 (%d)\n", g_lightRaw);
        }
    }

    // 4) ZY01 噪音全周期累积峰峰值 + 均值（消除 97% 盲窗）
    sampleNoiseWindow();

    // 5) AHT20 每 2 秒更新一次温湿度（含断线重探测与超量程过滤）
    if (now - g_lastAhtMs >= 2000UL) {
        g_lastAhtMs = now;
        readAHT20BlockingShort();
    }
}

// ---------- 第 3 层：有限状态机 FSM ----------
static void updateFsm(uint32_t now) {
    bool anyFault = (g_cbFault || g_cbBlocked || g_zbLinkLost || g_jsFault || g_jsStuck);
    if (anyFault) {
        g_state = STATE_FAULT_DEGRADED;
        g_warnLight = false;
        g_warnPosture = false;
        return;
    }

    if (g_state == STATE_FAULT_DEGRADED) {
        g_state = STATE_AWAY_TIMER;
        g_awayStartMs = now;
        rgbFlashWhiteTwice();
        Serial.println("[RECOVERED] 系统核心故障全部解除，恢复正常运行");
    }

    bool hasObject = (g_hasZigbeeUs || g_useUltrasonic) ? (g_distCm >= 2.0f && g_distCm <= g_distEmptyCm) : true;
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
                g_warnLight = LIGHT_INVERTED ? (g_lightRaw > g_lightDarkTh) : (g_lightRaw < LIGHT_LOW_TH);
                if ((g_hasZigbeeUs || g_useUltrasonic) && g_distCm >= 0.0f && g_distCm < DIST_POSTURE_CM) {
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
            g_state = STATE_AWAY_TIMER;
            g_awayStartMs = now;
            break;
    }
}

// ---------- 第 4 层：WS2812 RGB 反馈与串口交互 ----------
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
    Serial.printf("[%s] dist=%.1fcm | vib=%.3fg | xyz=(%.2f,%.2f,%.2f) | light=%d | noise=%d",
                  stateName(g_state), g_distCm, g_vibG, g_ax, g_ay, g_az, g_lightRaw, g_noiseP2P);
    if (g_hasAHT20) {
        Serial.printf(" | temp=%.2fC | hum=%.1f%%", g_tempC, g_humPct);
    }
    Serial.printf(" | mode=%s", g_demoMode ? "DEMO" : "REAL");
    if (g_state == STATE_AWAY_TIMER) {
        uint32_t t2Ms = g_demoMode ? T2_DEMO_MS : T2_REAL_MS;
        uint32_t elapsed = now - g_awayStartMs;
        uint32_t remainSec = (elapsed < t2Ms) ? ((t2Ms - elapsed) / 1000UL) : 0;
        Serial.printf(" | remain=%lus", static_cast<unsigned long>(remainSec));
    }
    if (g_warnLight && !g_gmStuck) Serial.print(" | WARN_LIGHT");
    if (g_warnPosture) Serial.print(" | WARN_POSTURE");

    // ZY01 断线/饱和检测（必须在 resetNoiseWindow() 前评估本报告周期统计值）
    if (g_nWinCnt > 0) {
        if (g_noiseP2P == 0 || g_noiseAvg >= 4080) {
            g_zyOkCnt = 0;
            if (!g_zyStuck && ++g_zyErrCnt >= 3) {
                g_zyStuck = true;
                Serial.printf("[FAULT] ERR_ZY01_STUCK 噪音无底噪或饱和 (p2p=%d avg=%d)\n", g_noiseP2P, g_noiseAvg);
            }
        } else if (g_noiseP2P >= 10 && g_noiseAvg < 4000) {
            g_zyErrCnt = 0;
            if (g_zyStuck && ++g_zyOkCnt >= 2) {
                g_zyStuck = false;
                Serial.println("[RECOVERED] ZY01 噪音传感器恢复正常");
            }
        }
    }

    Serial.printf(" | nstat=%d-%d/%d", g_noiseMin, g_noiseMax, g_noiseAvg);
    Serial.print(" | faults=");
    bool firstF = true;
    auto addF = [&](const char* code) {
        if (!firstF) Serial.print(',');
        Serial.print(code);
        firstF = false;
    };
    if (g_zbLinkLost) addF("ERR_ZB_LINK_LOST");
    if (g_cbFault)    addF("ERR_CS01_TIMEOUT");
    if (g_cbBlocked)  addF("ERR_CS01_BLOCKED");
    if (g_jsFault)    addF("ERR_JS01_NACK");
    if (g_jsStuck)    addF("ERR_JS01_STUCK");
    if (g_gmStuck)    addF("ERR_GM01_STUCK");
    if (g_gmGlare)    addF("WARN_LIGHT_GLARE");
    if (g_zyStuck)    addF("ERR_ZY01_STUCK");
    if (g_ahtFault)   addF("ERR_AHT20_NACK");
    if (g_ahtRange)   addF("ERR_AHT20_RANGE");
    if (g_envBreath)  addF("WARN_ENV_BREATH");
    if (g_shockHoldUntilMs > 0 && now < g_shockHoldUntilMs) addF("WARN_SHOCK_FILTERED");
    if (firstF) Serial.print("NONE");

    Serial.printf(" | zb=%lu", static_cast<unsigned long>(g_zbByteCnt));
    resetNoiseWindow();
    if (g_zbLastLine.length() > 0) {
        Serial.printf("(%s)", g_zbLastLine.c_str());
    } else if (g_zbByteCnt > 0) {
        Serial.print(" hex=");
        for (int i = 0; i < 8; i++) Serial.printf("%02X,", g_zbHex[i]);
    }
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
    Serial.printf("[SELFTEST] JS01(0x%02X)=%s | AHT20=%s | GM01=%d | ZY01_P2P=%d | US=%s\n",
                  g_jsAddr, g_jsFault ? "ERR" : "OK",
                  g_hasAHT20 ? "OK" : "NONE",
                  g_lightRaw, g_noiseP2P,
                  g_useUltrasonic ? (g_cbFault ? "ERR" : "OK") : "BYPASS");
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

// 自动侦测 GPIO18 上的 CC2530 真实波特率并打印解码样本
static uint32_t g_zbBaud = 115200UL;
static void scanZigbeeBaud() {
    const uint32_t bauds[] = { 115200UL, 57600UL, 38400UL, 19200UL, 9600UL, 230400UL };
    Serial.println("[ZB_SCAN] 测量 GPIO18 静态电平与最短跳变...");
    pinMode(PIN_ZB_RX, INPUT);
    uint32_t t0 = micros();
    int last = digitalRead(PIN_ZB_RX);
    uint32_t minW = 999999UL, maxW = 0, lastT = t0, edges = 0;
    while ((micros() - t0) < 400000UL) {
        int v = digitalRead(PIN_ZB_RX);
        if (v != last) {
            uint32_t dt = micros() - lastT;
            if (edges > 0) {
                if (dt < minW) minW = dt;
                if (dt > maxW) maxW = dt;
            }
            lastT = micros();
            last = v;
            edges++;
        }
    }
    Serial.printf("  idle=%d | edges=%lu | min_pulse=%luus | max_pulse=%luus\n",
                  last, static_cast<unsigned long>(edges),
                  static_cast<unsigned long>(minW), static_cast<unsigned long>(maxW));
    for (uint32_t b : bauds) {
        Serial1.end();
        Serial1.begin(b, SERIAL_8N1, PIN_ZB_RX, PIN_ZB_TX);
        uint32_t ts = millis();
        String sample = "";
        int asciiOk = 0, total = 0;
        while ((millis() - ts) < 450UL && total < 40) {
            if (Serial1.available()) {
                uint8_t ch = static_cast<uint8_t>(Serial1.read());
                total++;
                if (ch >= 32 && ch <= 126) { asciiOk++; sample += static_cast<char>(ch); }
                else if (ch == '\r' || ch == '\n') { asciiOk++; sample += ' '; }
                else { sample += '.'; }
            }
        }
        Serial.printf("  baud=%6lu | total=%2d | ok=%2d | '%s'\n",
                      static_cast<unsigned long>(b), total, asciiOk, sample.c_str());
        if (sample.indexOf("US:") >= 0) {
            g_zbBaud = b;
            Serial.printf("  >>> 锁定波特率: %lu <<<\n", static_cast<unsigned long>(b));
            return;
        }
    }
    Serial1.end();
    Serial1.begin(g_zbBaud, SERIAL_8N1, PIN_ZB_RX, PIN_ZB_TX);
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
    else if (cmd == "scan")     Serial.printf("[SCAN] JS01=0x%02X (%s) | AHT20=%s\n", g_jsAddr, accelInit() ? "OK" : "ERR", g_hasAHT20 ? "OK" : "NONE");
    else if (cmd == "us on")    { g_useUltrasonic = true;  Serial.println("[CFG] 已开启超声波占位检测"); }
    else if (cmd == "us off")   { g_useUltrasonic = false; Serial.println("[CFG] 已关闭超声波（模拟有物演练）"); }
    else if (cmd == "zbscan")   { scanZigbeeBaud(); }
    else if (cmd.startsWith("thresh ")) {
        float tv = cmd.substring(7).toFloat();
        if (tv >= 8.0f && tv <= 150.0f) {
            g_distEmptyCm = tv;
            Serial.printf("[CFG] 有物/空桌判定阈值已更新: <= %.1fcm\n", g_distEmptyCm);
        } else {
            Serial.println("[WARN] thresh 范围需在 8~150 cm 之间");
        }
    }
    else if (cmd.startsWith("lth ")) {
        int sp = cmd.indexOf(' ', 4);
        if (sp > 4) {
            int gTh = cmd.substring(4, sp).toInt();
            int dTh = cmd.substring(sp + 1).toInt();
            if (gTh >= 5 && gTh < dTh && dTh <= 3900) {
                g_lightGlareTh = gTh;
                g_lightDarkTh = dTh;
                Serial.printf("[CFG] 光敏阈值已同步: 强光<=%d | 偏暗>%d\n", g_lightGlareTh, g_lightDarkTh);
            } else {
                Serial.println("[WARN] lth 参数需满足 5 <= glare < dark <= 3900");
            }
        }
    }
    else Serial.println("[WARN] 可用命令: demo | real | status | selftest | scan | thresh <cm> | lth <glare> <dark> | us on | us off");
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
    Serial1.begin(115200UL, SERIAL_8N1, PIN_ZB_RX, PIN_ZB_TX);  // 接收 CC2530 超声波帧

    initWatchdog();
    rgbFlashWhiteTwice();

    bool jsOk = accelInit();
    initAHT20();
    Serial.println("\n=== DeskGuard 主状态机闭环启动 (ESP32-S3) ===");
    Serial.printf("开机自检: JS01(0x%02X)=%s | AHT20=%s\n",
                  g_jsAddr, jsOk ? "OK" : "NOT_FOUND", g_hasAHT20 ? "OK" : "NONE");
    g_bootMs       = millis();
    g_lastZbUsMs   = millis();
    g_lastMotionMs = millis();
    g_awayStartMs  = millis();
    g_state = jsOk ? STATE_STUDYING : STATE_AWAY_TIMER;
}

void loop() {
    const uint32_t now = millis();
    esp_task_wdt_reset();

    handleBootButton();
    handleSerialCommand(now);
    pollZigbeeUltrasonic(now);

    // 连续高速采样 ZY01（零盲窗抓峰）与 GM01（全 100ms 积分消除 50Hz/100Hz 灯光频闪）
    {
        int nv = analogRead(PIN_NOISE_AO);
        if (nv < g_nWinMin) g_nWinMin = nv;
        if (nv > g_nWinMax) g_nWinMax = nv;
        g_nWinSum += static_cast<uint32_t>(nv);
        g_nWinCnt++;
        g_lWinSum += static_cast<uint32_t>(analogRead(PIN_LIGHT_AO));
        g_lWinCnt++;
    }

    if (now - g_lastSampleMs >= SAMPLE_INTERVAL_MS) {
        g_lastSampleMs = now;
        sampleAllSensors(now);
        updateFsm(now);
    }

    if (now - g_lastReportMs >= 500UL) {
        g_lastReportMs = now;
        printStatus(now);
    }

    rgbUpdate(selectRgbPattern());
}

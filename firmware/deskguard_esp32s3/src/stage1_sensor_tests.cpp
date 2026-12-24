// ============================================================================
// stage1_sensor_tests.cpp —— 阶段 1B：单传感器测试与 I2C 芯片自动侦察
// 功能：
//   1) 自动扫描 I2C 总线（GPIO8=SDA, GPIO9=SCL），识别：
//      - 实验室 JS01 常见三轴芯片（ADXL345 / MPU6050 / LIS3DH / MMA8452）
//      - 自备微环境模块 AHT20 (0x38) + BMP280 (0x76/0x77)
//      - 自备掉电存储模块 AT24Cxx (0x50~0x57)
//   2) 每 1000ms 打印一次：CB01 距离、GM01 ADC、JS01 在线状态、
//      以及 AHT20 实时温度(℃)/湿度(%RH)（对着哈气就能立刻看到飙升！）
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "pins.h"
#include "config.h"
#include "common/rgb_indicator.h"

static uint8_t g_detectedAccelAddr = 0x00;
static const char* g_detectedAccelName = "未检测到";
static bool g_hasAHT20  = false;
static bool g_hasBMP280 = false;
static uint8_t g_bmpAddr = 0x00;
static uint8_t g_eepromAddr = 0x00;
static bool    g_eepromOnWire1 = false;
static uint32_t g_lastPrintMs = 0;

// 读取指定 I2C 设备的单个寄存器（返回是否成功）
static bool readI2CReg(uint8_t addr, uint8_t reg, uint8_t& val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<int>(addr), 1) != 1) return false;
    val = Wire.read();
    return true;
}

// 初始化 AHT20（发软复位与初始化指令）
static void initAHT20() {
    delay(40);
    Wire.beginTransmission(0x38);
    Wire.write(0xBE);
    Wire.write(0x08);
    Wire.write(0x00);
    Wire.endTransmission();
    delay(10);
}

// 零外部库读取 AHT20 温度(℃)和湿度(%RH)
static bool readAHT20(float& tempC, float& humPct) {
    Wire.beginTransmission(0x38);
    Wire.write(0xAC);
    Wire.write(0x33);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) return false;

    delay(80);  // 等待 AHT20 完成测量
    if (Wire.requestFrom(0x38, 7) < 6) return false;

    uint8_t buf[7] = {0};
    for (int i = 0; i < 7 && Wire.available(); i++) {
        buf[i] = Wire.read();
    }
    // 忙标志位检查（bit7 == 1 表示仍在测量）
    if (buf[0] & 0x80) return false;

    uint32_t rawHum = (static_cast<uint32_t>(buf[1]) << 12) |
                      (static_cast<uint32_t>(buf[2]) << 4) |
                      ((buf[3] & 0xF0) >> 4);
    uint32_t rawTmp = (static_cast<uint32_t>(buf[3] & 0x0F) << 16) |
                      (static_cast<uint32_t>(buf[4]) << 8) |
                      buf[5];

    humPct = (rawHum * 100.0f) / 1048576.0f;
    tempC  = (rawTmp * 200.0f) / 1048576.0f - 50.0f;
    return true;
}

// 扫描 I2C 总线并识别所有已接模块
static void scanI2CAndIdentify() {
    Serial.println("[I2C] 开始扫描硬件 I2C0 (SDA=GPIO8, SCL=GPIO9)...");
    g_detectedAccelAddr = 0x00;
    g_detectedAccelName = "未检测到";
    g_hasAHT20  = false;
    g_hasBMP280 = false;
    g_bmpAddr   = 0x00;
    g_eepromAddr = 0x00;
    g_eepromOnWire1 = false;

    int foundCount = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            foundCount++;
            Serial.printf("  -> 发现设备地址: 0x%02X", addr);

            uint8_t id = 0;
            if (addr == 0x38) {
                g_hasAHT20 = true;
                Serial.print("  [识别为 AHT20 温湿度传感器]");
            } else if ((addr == 0x76 || addr == 0x77) && readI2CReg(addr, 0xD0, id)) {
                g_hasBMP280 = true;
                g_bmpAddr = addr;
                if (id == 0x58)      Serial.print("  [识别为 BMP280 气压传感器 CHIP_ID=0x58]");
                else if (id == 0x60) Serial.print("  [识别为 BME280 温湿气压传感器 CHIP_ID=0x60]");
                else                 Serial.printf("  [CHIP_ID=0x%02X]", id);
            } else if (addr >= 0x50 && addr <= 0x57) {
                // 注意：ADXL345 默认地址 0x53，先校验 DEVID(0x00)==0xE5 再判定为 AT24Cxx
                if (addr == 0x53 && readI2CReg(addr, 0x00, id) && id == 0xE5) {
                    g_detectedAccelAddr = addr;
                    g_detectedAccelName = "ADXL345 (DEVID=0xE5)";
                    Serial.print("  [识别为 ADXL345 三轴加速度]");
                } else {
                    if (g_eepromAddr == 0x00) g_eepromAddr = addr;
                    Serial.print("  [疑似 AT24Cxx EEPROM 存储器]");
                }
            } else if ((addr == 0x68 || addr == 0x69) && readI2CReg(addr, 0x75, id)) {
                if (id == 0x68 || id == 0x70 || id == 0x71) {
                    g_detectedAccelAddr = addr;
                    g_detectedAccelName = "MPU6050/兼容芯片";
                    Serial.printf("  [识别为 MPU 系列 WHO_AM_I=0x%02X]", id);
                }
            } else if ((addr == 0x18 || addr == 0x19) && readI2CReg(addr, 0x0F, id) && id == 0x33) {
                g_detectedAccelAddr = addr;
                g_detectedAccelName = "LIS3DH (WHO_AM_I=0x33)";
                Serial.print("  [识别为 LIS3DH 三轴加速度]");
            } else if ((addr == 0x1C || addr == 0x1D) && readI2CReg(addr, 0x0D, id)) {
                if (id == 0x1A) {
                    g_detectedAccelAddr = addr;
                    g_detectedAccelName = "MMA8451 (WHO_AM_I=0x1A)";
                    Serial.print("  [识别为 MMA8451 三轴加速度]");
                } else if (id == 0x2A) {
                    g_detectedAccelAddr = addr;
                    g_detectedAccelName = "MMA8452Q (WHO_AM_I=0x2A)";
                    Serial.print("  [识别为 MMA8452Q 三轴加速度]");
                } else {
                    Serial.printf("  [0x%02X WHO_AM_I=0x%02X]", addr, id);
                }
            }
            Serial.println();
        }
    }

    if (foundCount == 0) {
        Serial.println("[I2C0] 未发现任何设备！请检查 VCC(3.3V)/GND/SDA(GPIO8)/SCL(GPIO9) 接线。");
    } else {
        Serial.printf("[I2C0] 共发现 %d 个设备 | AHT20=%s | BMP280=0x%02X | EEPROM=0x%02X | JS01=%s\n",
                      foundCount,
                      g_hasAHT20 ? "OK" : "NO",
                      g_bmpAddr,
                      g_eepromAddr,
                      g_detectedAccelName);
        if (g_hasAHT20) initAHT20();
        if (g_detectedAccelAddr == 0x1C || g_detectedAccelAddr == 0x1D) {
            // 唤醒 MMA8451/8452进入 Active 模式（CTRL_REG1 0x2A = 0x01，默认 ±2g）
            Wire.beginTransmission(g_detectedAccelAddr);
            Wire.write(0x2A);
            Wire.write(0x01);
            Wire.endTransmission();
        }
    }

    // 再扫描硬件 I2C1 (SDA=GPIO15, SCL=GPIO16)
    Serial.printf("[I2C1] 引脚电平检查(上拉后): SDA(GPIO%u)=%d, SCL(GPIO%u)=%d\n",
                  PIN_I2C1_SDA, digitalRead(PIN_I2C1_SDA),
                  PIN_I2C1_SCL, digitalRead(PIN_I2C1_SCL));
    Serial.println("[I2C1] 开始扫描硬件 I2C1 (SDA=GPIO15, SCL=GPIO16, 10kHz)...");
    int found1 = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        Wire1.beginTransmission(addr);
        if (Wire1.endTransmission() == 0) {
            found1++;
            Serial.printf("  -> [I2C1] 发现设备地址: 0x%02X", addr);
            if (addr >= 0x50 && addr <= 0x57) {
                if (g_eepromAddr == 0x00) {
                    g_eepromAddr = addr;
                    g_eepromOnWire1 = true;
                }
                Serial.print("  [识别为 AT24Cxx EEPROM 存储器]");
            }
            Serial.println();
        }
    }
    if (found1 == 0) {
        Serial.println("[I2C1] 10kHz 仍未发现设备！");
    } else {
        Serial.printf("[I2C1] 共发现 %d 个设备\n", found1);
    }
}

// 读取 CB01 超声波：返回脉宽(us)，0 表示超时/未接
static uint32_t readUltrasonicUs(float& outCm) {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);

    uint32_t dur = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
    outCm = (dur == 0) ? -1.0f : (dur / 58.3f);
    return dur;
}

// 读取 ZY01 噪音峰峰值（在 20ms 窗口内采 max - min，安静时小、说话/拍手时飙升）
static int readNoisePeakToPeak(int& outRawCenter) {
    uint32_t t0 = millis();
    int minVal = 4095, maxVal = 0;
    long sum = 0;
    int cnt = 0;
    while (millis() - t0 < 20UL) {
        int v = analogRead(PIN_NOISE_AO);
        if (v < minVal) minVal = v;
        if (v > maxVal) maxVal = v;
        sum += v;
        cnt++;
    }
    outRawCenter = (cnt > 0) ? static_cast<int>(sum / cnt) : 0;
    return (maxVal >= minVal) ? (maxVal - minVal) : 0;
}

// 连续 10 次超声波诊断：打印触发前 ECHO 静态电平 + 原始脉宽(us) + 换算距离
static void runUltrasonicDiag() {
    Serial.println("[US_DIAG] 开始连续 10 次超声波回波诊断 (GPIO4=TRIG, GPIO5=ECHO, PULLDOWN)...");
    for (int i = 1; i <= 10; i++) {
        int idleLevel = digitalRead(PIN_US_ECHO);
        digitalWrite(PIN_US_TRIG, LOW);
        delayMicroseconds(4);
        digitalWrite(PIN_US_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_US_TRIG, LOW);
        uint32_t dur = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
        float cm = (dur == 0) ? -1.0f : (dur / 58.3f);
        const char* tag = (dur == 0) ? "TIMEOUT" : (dur < 116 ? "GLITCH(<2cm)" : "VALID");
        Serial.printf("  #%02d | echo_idle=%d | dur=%5luus | dist=%6.1fcm | %s\n",
                      i, idleLevel, static_cast<unsigned long>(dur), cm, tag);
        delay(65); // HC-SR04 官方建议测量间隔 >= 60ms
    }
    Serial.println("[US_DIAG] 结束。");
}

// 波形边沿抓拍：触发后记录 25ms 内 GPIO5 的前 8 次电平跳变时间戳(us)
static void runEchoWaveform() {
    Serial.println("[US_WAVE] 触发前检查 GPIO4(TRIG)/GPIO5(ECHO)...");
    // 1) 正常方向 TRIG=4 -> ECHO=5
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(20);
    int idle5 = digitalRead(PIN_US_ECHO);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(15);
    digitalWrite(PIN_US_TRIG, LOW);
    uint32_t t0 = micros();
    int last = digitalRead(PIN_US_ECHO);
    uint32_t ts[12];
    int lv[12];
    int n = 0;
    while ((micros() - t0) < 25000UL && n < 12) {
        int v = digitalRead(PIN_US_ECHO);
        if (v != last) {
            ts[n] = micros() - t0;
            lv[n] = v;
            n++;
            last = v;
        }
    }
    Serial.printf("  idle_echo=%d | 25ms 内跳变次数=%d\n", idle5, n);
    for (int i = 0; i < n; i++) {
        Serial.printf("    edge #%d: t=%5luus -> %d\n", i + 1, static_cast<unsigned long>(ts[i]), lv[i]);
    }
    // 2) 测试更宽 20us TRIG + 长等待
    delay(70);
    Serial.printf("  [70ms 后复测] echo=%d, 仅测 >50us 脉冲: ", digitalRead(PIN_US_ECHO));
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(20);
    digitalWrite(PIN_US_TRIG, LOW);
    uint32_t tw = micros();
    uint32_t rise = 0, fall = 0;
    while ((micros() - tw) < 30000UL) {
        if (digitalRead(PIN_US_ECHO) == HIGH) {
            rise = micros() - tw;
            uint32_t tH = micros();
            while (digitalRead(PIN_US_ECHO) == HIGH && (micros() - tH) < 25000UL) {}
            uint32_t pw = micros() - tH;
            if (pw >= 50UL) { fall = pw; break; }
        }
    }
    Serial.printf("rise=%luus, valid_pw=%luus (%.1fcm)\n",
                  static_cast<unsigned long>(rise),
                  static_cast<unsigned long>(fall),
                  fall / 58.3f);
}

// 动态引脚测试：ustest <trig> <echo>（不改 pins.h，快速换脚对比排查）
static void runCustomPinTest(int trigPin, int echoPin) {
    if (trigPin < 1 || echoPin < 1 || trigPin == echoPin || trigPin > 48 || echoPin > 48) {
        Serial.println("[US_PIN] 引脚参数无效，示例: ustest 11 12");
        return;
    }
    pinMode(trigPin, OUTPUT);
    digitalWrite(trigPin, LOW);
    pinMode(echoPin, INPUT_PULLDOWN);
    delay(20);
    Serial.printf("[US_PIN] 切换测试 TRIG=GPIO%d, ECHO=GPIO%d (PULLDOWN), idle=%d\n",
                  trigPin, echoPin, digitalRead(echoPin));
    for (int i = 1; i <= 6; i++) {
        digitalWrite(trigPin, LOW);
        delayMicroseconds(4);
        digitalWrite(trigPin, HIGH);
        delayMicroseconds(15);
        digitalWrite(trigPin, LOW);
        uint32_t t0 = micros();
        uint32_t rise = 0, pw = 0;
        while ((micros() - t0) < 25000UL) {
            if (digitalRead(echoPin) == HIGH) {
                rise = micros() - t0;
                uint32_t tH = micros();
                while (digitalRead(echoPin) == HIGH && (micros() - tH) < 25000UL) {}
                pw = micros() - tH;
                break;
            }
        }
        const char* tag = (rise == 0) ? "TIMEOUT" : (pw < 116 ? "GLITCH(<2cm)" : "VALID");
        Serial.printf("  #%02d | rise=%5luus | pw=%5luus | dist=%6.1fcm | %s\n",
                      i, static_cast<unsigned long>(rise), static_cast<unsigned long>(pw),
                      pw / 58.3f, tag);
        delay(65);
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(400);

    rgbInit();
    rgbFlashWhiteTwice();

    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT_PULLDOWN);
    analogReadResolution(12);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    pinMode(PIN_I2C1_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C1_SCL, INPUT_PULLUP);
    Wire1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 10000UL);  // 10kHz 低速兼容无外部上拉小板
    Wire1.setTimeOut(I2C_TIMEOUT_MS);

    Serial.println("\n=== DeskGuard · 单传感器测试与 I2C 自动侦察 (Stage 1B) ===");
    Serial.println("串口输入 'scan' 可随时重新扫描 I2C 总线");
    scanI2CAndIdentify();
}

void loop() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        cmd.toLowerCase();
        if (cmd == "scan") {
            scanI2CAndIdentify();
        } else if (cmd == "usdiag") {
            runUltrasonicDiag();
        } else if (cmd == "usecho") {
            runEchoWaveform();
        } else if (cmd.startsWith("ustest")) {
            int tp = PIN_US_TRIG, ep = PIN_US_ECHO;
            sscanf(cmd.c_str(), "ustest %d %d", &tp, &ep);
            runCustomPinTest(tp, ep);
        }
    }

    if (millis() - g_lastPrintMs >= 1000UL) {
        g_lastPrintMs = millis();

        float distCm = -1.0f;
        uint32_t durUs = readUltrasonicUs(distCm);
        int lightRaw = analogRead(PIN_LIGHT_AO);
        int noiseCenter = 0;
        int noiseP2P = readNoisePeakToPeak(noiseCenter);

        bool anyI2COk = g_hasAHT20 || g_hasBMP280 || (g_eepromAddr != 0x00) || (g_detectedAccelAddr != 0x00);

        Serial.printf("[RAW] CB01: %.1fcm(%luus) | GM01: %d/4095 | ZY01_P2P: %d(avg=%d)",
                      distCm, static_cast<unsigned long>(durUs), lightRaw, noiseP2P, noiseCenter);

        if (g_hasAHT20) {
            float t = 0.0f, h = 0.0f;
            if (readAHT20(t, h)) {
                Serial.printf(" | AHT20: %.2fC / %.1f%%RH", t, h);
            } else {
                Serial.print(" | AHT20: READ_ERR");
            }
        }
        if (g_eepromAddr != 0x00) {
            TwoWire& bus = g_eepromOnWire1 ? Wire1 : Wire;
            bus.beginTransmission(g_eepromAddr);
            Serial.printf(" | AT24Cxx(0x%02X,%s): %s", g_eepromAddr,
                          g_eepromOnWire1 ? "I2C1" : "I2C0",
                          bus.endTransmission() == 0 ? "ONLINE" : "OFFLINE");
        }
        if (g_detectedAccelAddr != 0x00) {
            Wire.beginTransmission(g_detectedAccelAddr);
            Wire.write(0x01);
            if (Wire.endTransmission(false) == 0 && Wire.requestFrom(static_cast<int>(g_detectedAccelAddr), 6) == 6) {
                uint8_t d[6];
                for (int i = 0; i < 6; i++) d[i] = Wire.read();
                int16_t rx = static_cast<int16_t>((d[0] << 8) | d[1]) >> 2;
                int16_t ry = static_cast<int16_t>((d[2] << 8) | d[3]) >> 2;
                int16_t rz = static_cast<int16_t>((d[4] << 8) | d[5]) >> 2;
                float ax = rx / 4096.0f, ay = ry / 4096.0f, az = rz / 4096.0f;
                float vib = fabsf(sqrtf(ax * ax + ay * ay + az * az) - 1.0f);
                Serial.printf(" | JS01(0x%02X): ONLINE xyz=(%.2f,%.2f,%.2f) vib=%.3fg",
                              g_detectedAccelAddr, ax, ay, az, vib);
            } else {
                Serial.printf(" | JS01(0x%02X): OFFLINE", g_detectedAccelAddr);
            }
        }
        Serial.println();

        rgbUpdate(anyI2COk ? RGB_STUDYING : RGB_FAULT);
    }
}

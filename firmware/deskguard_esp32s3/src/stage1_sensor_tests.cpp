// ============================================================================
// stage1_sensor_tests.cpp —— 阶段 1B：单传感器测试与 I2C 三轴芯片自动侦察
// 用途：周二下午领到实验室传感器（CB01 / JS01 / GM01）后先烧录这个程序！
//   1) 自动扫描 I2C 总线（GPIO8=SDA, GPIO9=SCL），识别 JS01 具体用的哪颗芯片
//      （常见如 ADXL345 / MPU6050 / LIS3DH / MMA8452）并打印器件 ID
//   2) 每 500ms 打印一次：CB01 原始脉宽(us)和距离(cm)、JS01 在线状态、GM01 ADC(0~4095)
//   3) 直接把实测数据抄进 docs/03-功能说明-第2组.md 和 docs/04-迭代日志-第2组.md！
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include "pins.h"
#include "config.h"
#include "common/rgb_indicator.h"

static uint8_t g_detectedAccelAddr = 0x00;
static const char* g_detectedAccelName = "未检测到";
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

// 扫描 I2C 总线并尝试识别常见数字三轴加速度计型号
static void scanI2CAndIdentifyAccel() {
    Serial.println("[I2C] 开始扫描硬件 I2C0 (SDA=GPIO8, SCL=GPIO9)...");
    g_detectedAccelAddr = 0x00;
    g_detectedAccelName = "未检测到";

    int foundCount = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        Wire.beginTransmission(addr);
        uint8_t err = Wire.endTransmission();
        if (err == 0) {
            foundCount++;
            Serial.printf("  -> 发现设备地址: 0x%02X", addr);

            uint8_t id = 0;
            // ADXL345: 常用地址 0x53 或 0x1D，DEVID(0x00) == 0xE5
            if ((addr == 0x53 || addr == 0x1D) && readI2CReg(addr, 0x00, id) && id == 0xE5) {
                g_detectedAccelAddr = addr;
                g_detectedAccelName = "ADXL345 (DEVID=0xE5)";
                Serial.print("  [识别为 ADXL345]");
            }
            // MPU6050: 常用地址 0x68 或 0x69，WHO_AM_I(0x75) == 0x68
            else if ((addr == 0x68 || addr == 0x69) && readI2CReg(addr, 0x75, id)) {
                if (id == 0x68 || id == 0x70 || id == 0x71) {
                    g_detectedAccelAddr = addr;
                    g_detectedAccelName = "MPU6050/兼容芯片";
                    Serial.printf("  [识别为 MPU 系列 WHO_AM_I=0x%02X]", id);
                }
            }
            // LIS3DH: 常用地址 0x18 或 0x19，WHO_AM_I(0x0F) == 0x33
            else if ((addr == 0x18 || addr == 0x19) && readI2CReg(addr, 0x0F, id) && id == 0x33) {
                g_detectedAccelAddr = addr;
                g_detectedAccelName = "LIS3DH (WHO_AM_I=0x33)";
                Serial.print("  [识别为 LIS3DH]");
            }
            // MMA8452Q: 常用地址 0x1C 或 0x1D，WHO_AM_I(0x0D) == 0x2A
            else if ((addr == 0x1C || addr == 0x1D) && readI2CReg(addr, 0x0D, id) && id == 0x2A) {
                g_detectedAccelAddr = addr;
                g_detectedAccelName = "MMA8452Q (WHO_AM_I=0x2A)";
                Serial.print("  [识别为 MMA8452Q]");
            }
            Serial.println();
        }
    }

    if (foundCount == 0) {
        Serial.println("[I2C] 未发现任何设备，请检查 JS01 的 VCC(3.3V)/GND/SDA/SCL 接线！");
    } else {
        Serial.printf("[I2C] 共发现 %d 个设备 | 三轴识别结果: %s (addr=0x%02X)\n",
                      foundCount, g_detectedAccelName, g_detectedAccelAddr);
    }
}

// 读取 CB01 超声波：返回脉宽(us)，0 表示超时/断线
static uint32_t readUltrasonicUs(float& outCm) {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);

    uint32_t dur = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
    if (dur == 0) {
        outCm = -1.0f;
    } else {
        // 声速约 343m/s => 往返每 cm 约 58.3us
        outCm = dur / 58.3f;
    }
    return dur;
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(400);

    rgbInit();
    rgbFlashWhiteTwice();

    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT);

    analogReadResolution(12);  // ESP32-S3 12 位 ADC：0~4095

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    Serial.println("\n=== DeskGuard · 单传感器测试与 I2C 侦察 (Stage 1B) ===");
    Serial.println("串口输入 'scan' 可随时重新扫描 I2C 总线");
    scanI2CAndIdentifyAccel();
}

void loop() {
    // 支持串口随时重扫 I2C
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        cmd.toLowerCase();
        if (cmd == "scan") {
            scanI2CAndIdentifyAccel();
        }
    }

    if (millis() - g_lastPrintMs >= 500UL) {
        g_lastPrintMs = millis();

        float distCm = -1.0f;
        uint32_t durUs = readUltrasonicUs(distCm);
        int lightRaw = analogRead(PIN_LIGHT_AO);

        bool jsOnline = false;
        if (g_detectedAccelAddr != 0x00) {
            Wire.beginTransmission(g_detectedAccelAddr);
            jsOnline = (Wire.endTransmission() == 0);
        }

        Serial.printf("[RAW] CB01: %lu us (%.1f cm) | GM01: %d/4095 | JS01(0x%02X): %s\n",
                      static_cast<unsigned long>(durUs),
                      distCm,
                      lightRaw,
                      g_detectedAccelAddr,
                      jsOnline ? "ONLINE" : "OFFLINE/NACK");

        // 用板载彩灯直观提示 I2C 是否在线（绿=在线，紫=未检测到）
        rgbUpdate(jsOnline ? RGB_STUDYING : RGB_FAULT);
    }
}

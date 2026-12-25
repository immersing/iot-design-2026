#pragma once
// ============================================================================
// config.h —— 采样节拍、超时保护与判定阈值（集中管理）
// ⚠️ 下面所有标有 TODO 的数值均为初始参考值，周三/周四务必在实验室
//    用真实桌椅距离、翻书微动与室内灯光实测标定，并回填到《功能说明-第2组》！
// ============================================================================

#include <stdint.h>

// ---------- 串口与系统节拍 ----------
constexpr uint32_t SERIAL_BAUD_RATE     = 115200UL;
constexpr uint32_t SAMPLE_INTERVAL_MS   = 100UL;     // 传感器采样周期 100ms（10Hz）
constexpr uint32_t REPORT_INTERVAL_MS   = 1000UL;    // 串口常规打印周期 1s（不刷屏）
constexpr uint32_t DEBOUNCE_MS          = 40UL;      // BOOT 按键消抖时间

// ---------- 防死机超时与硬件看门狗 ----------
constexpr uint32_t I2C_TIMEOUT_MS       = 50UL;      // Wire.setTimeOut 超时（防拔线卡死）
constexpr uint32_t US_TIMEOUT_US        = 25000UL;   // 超声波 pulseIn 超时（约 4.2m）
constexpr uint32_t WDT_TIMEOUT_SEC      = 5UL;       // 硬件看门狗超时 5 秒

// ---------- CB01 超声波距离阈值（单位：cm） ----------
// TODO: 周三/周四按实际桌面到座椅距离实测标定
constexpr float DIST_EMPTY_CM           = 35.0f;     // 大于此值视为“座位前方无物（空闲）”（与 Web 阈值滑条一致，可用 thresh 指令实时修改）
constexpr float DIST_POSTURE_CM         = 30.0f;     // 15~30cm 持续视为“趴桌/坐姿过近”
constexpr float DIST_BLOCKED_CM         = 5.0f;      // 持续小于此值视为“探头被遮挡”
constexpr float DIST_UNBLOCK_CM         = 10.0f;     // 撤除遮挡恢复门限（滞回防抖）
constexpr float DIST_MAX_VALID_CM       = 400.0f;    // 超出物理量程视为异常读数
constexpr uint32_t BLOCKED_HOLD_MS      = 5000UL;    // 持续遮挡 5s 判定为故障遮挡

// ---------- JS01 三轴加速度去重力微动能量阈值（单位：g） ----------
// 定义：vib = |sqrt(ax^2 + ay^2 + az^2) - 1.0f|
// 静态平放时合加速度约 1g，vib ≈ 0；写字翻书产生小幅波动；猛拍桌子产生大尖峰
// TODO: 周三/周四用 stage1_sensor_tests 实测静止底噪、翻书与拍桌峰值后修改
constexpr float VIB_ACT_TH              = 0.08f;     // 大于此值算一次有效微动
constexpr float VIB_SHOCK_TH            = 0.50f;     // 大于此值视为猛拍桌子冲击尖峰（依据 12-25 实测拍桌 0.691g 标定）

// ---------- GM01 光敏传感器 ADC 阈值（12 位 0~4095） ----------
// 实测极性：本组 GM01 为“越亮数值越小（低电平），越暗数值越大（高电平）”
constexpr bool LIGHT_INVERTED           = true;      // true=亮低暗高，false=亮高暗低
constexpr int  LIGHT_LOW_TH             = 1200;      // 非反相时的低光阈值
constexpr int  LIGHT_DARK_INV_TH        = 1400;      // 反相(亮低暗高)时，高于此值判定为偏暗（强光<=60 / 正常61~1400 / 偏暗>1400）
constexpr int  LIGHT_GLARE_TH           = 3850;      // 高于此值视为手电强光直射（LIGHT_GLARE，非反相）
constexpr int  LIGHT_STUCK_LOW          = 5;         // 极值卡死下限（疑似断线/短路）
constexpr int  LIGHT_STUCK_HIGH         = 4090;      // 极值卡死上限（疑似断线/短路）

// ---------- 状态机时间与故障防抖计数 ----------
constexpr uint32_t T1_STILL_TO_AWAY_MS  = 5000UL;    // 有物但持续静止多久进暂离（演示易观察）
constexpr uint32_t T2_DEMO_MS           = 20000UL;   // 演示模式暂离超时：20 秒（快速录像/答辩切换）
constexpr uint32_t T2_REAL_MS           = 600000UL;  // 实际模式暂离超时：10 分钟（600 秒）
constexpr uint32_t EMPTY_CONFIRM_MS     = 3000UL;    // 离座空桌持续确认 3s，防瞬时晃动误清
constexpr uint32_t POSTURE_HOLD_MS      = 5000UL;    // 趴桌过近持续 5s 才提示 WARN_POSTURE
constexpr uint8_t  FAULT_COUNT_TH       = 5;         // 连续 K=5 次异常才切入故障态
constexpr uint8_t  RECOVER_COUNT_TH     = 3;         // 连续 M=3 次合法才判定 RECOVERED 恢复

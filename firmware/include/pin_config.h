#pragma once
// ============================================================
// 引脚分配表（ESP32-DevKitC / WROOM-32，30pin 通用板）
// 选脚原则：
//   1. 避开 strapping 脚 0 / 2 / 12 / 15，否则上电瞬间会被外设拉电平导致启动失败
//   2. 编码器用普通 GPIO（带内部上拉），不用 34-39（仅输入、无上拉）
//   3. ADC 用 ADC1 通道（34/35/36/39），避免 WiFi/BLE 开启时 ADC2 不可用
// ============================================================

// ---------- TB6612FNG 电机驱动 ----------
#define PIN_PWMA    25      // 左轮 PWM
#define PIN_AIN1    26      // 左轮方向 1
#define PIN_AIN2    27      // 左轮方向 2
#define PIN_PWMB    14      // 右轮 PWM
#define PIN_BIN1    32      // 右轮方向 1
#define PIN_BIN2    33      // 右轮方向 2
#define PIN_STBY    13      // 驱动使能（低电平 = 全桥关断，上电默认拉低）

// ---------- 霍尔编码器（AB 双相，11PPR × 270） ----------
#define PIN_ENC_LA  18
#define PIN_ENC_LB  19
#define PIN_ENC_RA  23
#define PIN_ENC_RB  4

// ---------- 电池电压检测 ----------
#define PIN_VBAT    34      // 仅输入脚，接分压中点
#define VBAT_DIV    6.0f    // 100k : 20k = 6:1，12.6V -> 2.1V

// ---------- I2C 总线（ToF / OLED / IMU 共用） ----------
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// ---------- 摄像头串口（预留，UART1） ----------
// 注意：UART0 已被 USB 调试占用，摄像头走 UART1
#define PIN_CAM_TX  17
#define PIN_CAM_RX  16

// ---------- 预留扩展脚 ----------
// 35/36/39 为仅输入脚，适合接限位开关、超声回波、霍尔等只读信号
// 不要用它们做输出，也不要接需要内部上拉的开漏器件
#define PIN_SPARE_1 35
#define PIN_SPARE_2 36
#define PIN_SPARE_3 39

// ============================================================
// 机械与传动常量（改轮径/减速比只改这里）
// ============================================================
#define ENC_PPR          11.0f      // 编码器每转脉冲数（电机轴）
#define GEAR_RATIO       270.0f     // 减速比
#define ENC_CPR_SINGLE   (ENC_PPR * GEAR_RATIO)   // 2970 单相脉冲/输出轴转
#define WHEEL_DIA_M      0.062f     // 轮径 62mm
#define WHEEL_CIRC_M     (3.14159265f * WHEEL_DIA_M)
#define MOTOR_RATED_RPM  28.0f      // 额定转速（带载）
#define MOTOR_NOLOAD_RPM 37.0f      // 空载转速

// ============================================================
// 安全阈值
// ============================================================
#define LINK_TIMEOUT_MS  500        // 通信超时，超过即停车（手册 7.3 要求）
#define VBAT_MIN_V       10.5f      // 3S 低压保护阈值
#define VBAT_MAX_V       12.9f      // 满电上限，用于百分比换算
#define STALL_RPM_EPS    1.5f       // 判定"没转"的转速门限
#define STALL_TIMEOUT_MS 1000       // 堵转判定时长

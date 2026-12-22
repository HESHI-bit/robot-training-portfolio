#pragma once
// ============================================================
// 引脚分配表（ESP32-S3-DevKitC N16R8）
// 选脚原则：
//   1. 避开 strapping 脚 0/3/45/46，上电瞬间不被外设拉电平
//   2. 编码器用普通 GPIO（带内部上拉）
//   3. ADC 用 ADC1 通道，避免 WiFi/BLE 开启时 ADC2 不可用
// ============================================================

// ---------- 台架模式开关 ----------
// 1 = 台架调试：跳过闭环自检、跳过传感器校验，缺件状态不跑真机逻辑
// 0 = 真机模式：完整闭环 + 传感器校验
#define BENCH_MODE  0

// ---------- BLE 开关 ----------
// 0 = 跳过 BLE 初始化，只用串口命令（USB 供电不足、BLE 启动触发 BOD 时用）
// 1 = 正常启用 BLE
// BLE 启动瞬间电流约 200mA，若 5V 轨内阻过大就会掉电复位。
// 关闭后 sendTelemetry / publishInfo / publishConfig 都有空指针保护，
// 系统照常运行，串口命令 T / E / V / S 全部可用。
#define ENABLE_BLE  1

// ---------- TB6612FNG 电机驱动（驱动板 1：M1 左前 / M2 右前） ----------
#define PIN_PWMA    12      // M1 左前 PWM   GPIO12（左5）
#define PIN_AIN1    14      // M1 方向 1     GPIO14（左3）
#define PIN_AIN2    13      // M1 方向 2     GPIO13（左4）
#define PIN_PWMB    9       // M2 右前 PWM   GPIO9（左8）
#define PIN_BIN1    11      // M2 方向 1     GPIO11（左6）
#define PIN_BIN2    10      // M2 方向 2     GPIO10（左7）
#define PIN_STBY1   6       // 驱动板 1 使能 GPIO6（左17）

// ---------- 驱动板 2（M3 左后 / M4 右后） ----------
#define PIN_PWMC    17      // M3 左后 PWM   GPIO17（左13）
#define PIN_AIN3    8       // M3 方向 1     GPIO8（左11）
#define PIN_AIN4    18      // M3 方向 2     GPIO18（左12）
#define PIN_PWMD    7       // M4 右后 PWM   GPIO7（左16）
#define PIN_BIN3    16      // M4 方向 1     GPIO16（左14）
#define PIN_BIN4    15      // M4 方向 2     GPIO15（左15）
#define PIN_STBY2   5       // 驱动板 2 使能 GPIO5（左18）

// ---------- 霍尔编码器 AB 双相（11PPR × 270，四个电机） ----------
// GPIO33-37 被 N16R8 的 Octal PSRAM 占用，不能当普通 GPIO。
// 原先分配在 35/36/37 会读到 PSRAM 的随机电平，已挪到 38/48 区间。
// A/B 相定义以实测为准：W0/W1/A 轮巡已验证四轮正转时计数方向一致（全为正）。
// 接线表里 E1A/E1B 的标注与此处不同，但那是手抄笔误（同 PWMB、E2B），
// 实际接线使符号正确。若按纸面标注对调 M1/M3，反而会让左轮符号翻转。
#define PIN_ENC_L1A 38      // M1 左前 A相 GPIO38（右12）
#define PIN_ENC_L1B 39      // M1 左前 B相 GPIO39（右13）
#define PIN_ENC_R1A 40      // M2 右前 A相 GPIO40（右14）
#define PIN_ENC_R1B 41      // M2 右前 B相 GPIO41（右15）
#define PIN_ENC_L2A 42      // M3 左后 A相 GPIO42（右16）
#define PIN_ENC_L2B 47      // M3 左后 B相 GPIO47（右5）
#define PIN_ENC_R2A 48      // M4 右后 A相 GPIO48（右6）
#define PIN_ENC_R2B 2       // M4 右后 B相 GPIO2（右17）

// 编码器中断开关。
// 真机模式必须开 1：否则 rpm 恒为 0，速度环失效、堵转检测失灵。
// 注意：编码器已挪到 38/39/40/41/42/47/48/2，接齐线后再上电，
// 悬空脚开中断会读进噪声导致计数乱跳。
#define ENC_INT_ENABLE  1

// ---------- 电池电压检测 ----------
#define PIN_VBAT    34      // 仅输入脚，接分压中点
#define VBAT_DIV    6.0f    // 100k : 20k = 6:1，12.6V -> 2.1V

// ---------- I2C 总线（ToF / OLED / IMU 共用） ----------
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// ---------- 摄像头串口（预留，当前未启用） ----------
// 状态：摄像头尚未决定是否加入，这两个脚实际空着。
// 若最终不加摄像头，GPIO16/17 可释放给其他用途（如第二颗 TB6612 的电机控制）。
// 若加，走 UART1（UART0 已被 USB 调试占用）。
#define PIN_CAM_TX  17
#define PIN_CAM_RX  16
#define USE_CAMERA  0

// ---------- 预留扩展脚 ----------
// 35/36/39 为仅输入脚，适合接限位开关、霍尔等只读信号，
// 也可作 I2C 设备的 XSHUT；不能做输出，也没有内部上拉。
// 超声波若加入，建议改用 I2C 的 VL53L0X（复用 21/22，不占新引脚），
// 而不是 HC-SR04（需要 5V 供电 + ECHO 分压）。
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
                                    // 真机模式：恢复 500ms，与 App 的 20Hz 控制帧匹配
                                    // （台架阶段曾放宽到 5s，现不用）
#define VBAT_MIN_V       10.5f      // 3S 低压保护阈值
#define VBAT_MAX_V       12.9f      // 满电上限，用于百分比换算
#define STALL_RPM_EPS    1.5f       // 判定"没转"的转速门限
#define STALL_TIMEOUT_MS 1000       // 堵转判定时长

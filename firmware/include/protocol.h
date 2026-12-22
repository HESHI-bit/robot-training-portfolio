#pragma once
#include <stdint.h>
#include <stddef.h>

// ============================================================
// 蓝牙通信协议（手机 <-> 小车）
//
// 设计原则：
//   1. 定长、小端、packed —— 解析零开销，不怕分包
//   2. 帧长 ≤ 20 字节 —— BLE 默认 MTU 23，payload 20，不需要协商 MTU
//   3. 每帧带 seq + CRC8 —— 丢帧可发现，坏帧直接丢弃
//   4. 控制帧只下发"意图"（油门+转向），差速混合在小车上算
//      —— 手机端不需要知道轮距、减速比，换底盘不用改 App
// ============================================================

#define PROTO_VERSION   0x01

// ---------- 帧头 ----------
#define HEAD_CTRL       0xA5        // 手机 -> 小车
#define HEAD_TELEM      0x5A        // 小车 -> 手机
#define HEAD_CONFIG     0xA6        // 手机 -> 小车（参数配置）

// ---------- 运行模式 ----------
#define MODE_STOP       0           // 主动停车（电机断电滑行）
#define MODE_RUN        1           // 速度模式
#define MODE_ESTOP      2           // 急停，锁存，必须收到 MODE_STOP 才解除

// ---------- 遥测状态位 ----------
#define FLAG_RUNNING    0           // bit0 电机正在输出
#define FLAG_LOWBAT     1           // bit1 电池低压
#define FLAG_STALL      2           // bit2 堵转/失速
#define FLAG_LINKLOST   3           // bit3 通信超时
#define FLAG_ESTOP      4           // bit4 急停锁存
#define FLAG_TOF_OK     5           // bit5 测距传感器就绪
#define FLAG_CAM_OK     6           // bit6 摄像头就绪
#define FLAG_IMU_OK     7           // bit7 IMU 就绪
#define FLAG_ENC_OK     8           // bit8 编码器有脉冲

// ============================================================
// 控制帧：手机 -> 小车，固定 6 字节
// ------------------------------------------------------------
//  [0] head      0xA5
//  [1] seq       0..255 循环，用于统计丢帧
//  [2] mode      MODE_*
//  [3] throttle  int8  -100..100   正=前进 负=后退
//  [4] steer     int8  -100..100   正=右转 负=左转
//  [5] crc       CRC8(bytes[0..4])
// ============================================================
struct __attribute__((packed)) CtrlFrame {
    uint8_t head;
    uint8_t seq;
    uint8_t mode;
    int8_t  throttle;
    int8_t  steer;
    uint8_t crc;
};

// ============================================================
// 遥测帧：小车 -> 手机，固定 14 字节（notify，20Hz）
// ------------------------------------------------------------
//  [0]    head      0x5A
//  [1]    seq
//  [2-3]  flags     uint16 位图（见 FLAG_*）
//  [4-5]  rpmL      int16  左轮转速 ×10（即 123 表示 12.3rpm）
//  [6-7]  rpmR      int16  右轮转速 ×10
//  [8-9]  vbat_mV   uint16 电池电压（mV）
//  [10]   distF     uint8  前向距离 cm，255 = 无效
//  [11]   distL     uint8  左侧距离 cm
//  [12]   distR     uint8  右侧距离 cm
//  [13]   crc       CRC8(bytes[0..12])
// ============================================================
struct __attribute__((packed)) TelemetryFrame {
    uint8_t  head;
    uint8_t  seq;
    uint16_t flags;
    int16_t  rpmL_x10;
    int16_t  rpmR_x10;
    uint16_t vbat_mV;
    uint8_t  distF;
    uint8_t  distL;
    uint8_t  distR;
    uint8_t  crc;
};

// ============================================================
// 配置帧：手机 -> 小车，固定 7 字节（可选，用于现场调参）
// ------------------------------------------------------------
//  [0] head      0xA6
//  [1] maxRpm    5..37        最高转速指令
//  [2] accRpm    5..60        加速度 rpm/s
//  [3] pwmCap    20..100      占空比上限 %
//  [4] kp_x10    0..255       Kp × 10
//  [5] ki_x10    0..255       Ki × 10
//  [6] crc       CRC8(bytes[0..5])
// ============================================================
struct __attribute__((packed)) ConfigFrame {
    uint8_t head;
    uint8_t maxRpm;
    uint8_t accRpm;
    uint8_t pwmCap;
    uint8_t kp_x10;
    uint8_t ki_x10;
    uint8_t crc;
};

static_assert(sizeof(CtrlFrame)      == 6,  "CtrlFrame 必须为 6 字节");
static_assert(sizeof(TelemetryFrame) == 14, "TelemetryFrame 必须为 14 字节");
static_assert(sizeof(ConfigFrame)    == 7,  "ConfigFrame 必须为 7 字节");

// ============================================================
// 固件版本（App 用来判断兼容性，改协议必须同步改这里）
// ============================================================
#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 2

// ============================================================
// 设备信息帧：车 -> 手机，固定 14 字节（只读，连接后读一次）
// ------------------------------------------------------------
//  App 拿这一帧就能把 rpm 换算成 cm/s，不用硬编码轮径
//
//  [0]    head       0xA7
//  [1]    protoVer   协议版本，当前 0x01
//  [2]    fwMajor    固件主版本
//  [3]    fwMinor    固件次版本
//  [4]    wheelDia   uint8  轮径 mm
//  [5]    encPpr     uint8  编码器线数（电机轴每转脉冲）
//  [6-7]  gearRatio  uint16 减速比
//  [8-9]  cprSingle  uint16 单相脉冲/输出轴转
//  [10]   maxRpm     uint8  指令上限转速
//  [11]   pwmCapPct  uint8  占空比上限 %
//  [12]   sensorBits uint8  传感器位图
//  [13]   crc        CRC8(0..12)
// ============================================================
#define HEAD_INFO       0xA7

// sensorBits 定义
#define SENSOR_TOF      0
#define SENSOR_CAM      1
#define SENSOR_IMU      2
#define SENSOR_INA219   3

struct __attribute__((packed)) InfoFrame {
    uint8_t  head;
    uint8_t  protoVer;
    uint8_t  fwMajor;
    uint8_t  fwMinor;
    uint8_t  wheelDia_mm;
    uint8_t  encPpr;
    uint16_t gearRatio;
    uint16_t cprSingle;
    uint8_t  maxRpm;
    uint8_t  pwmCapPct;
    uint8_t  sensorBits;
    uint8_t  crc;
};

static_assert(sizeof(InfoFrame) == 14, "InfoFrame 必须为 14 字节");

// ============================================================
// 命令帧：手机 -> 车，固定 3 字节（一次性动作，不是持续指令）
// ------------------------------------------------------------
//  [0] head  0xA8
//  [1] cmd   CMD_*
//  [2] crc   CRC8(0..1)
// ============================================================
#define HEAD_CMD        0xA8

#define CMD_CLEAR_ODOM   1   // 里程清零
#define CMD_RESET_CONFIG 2   // 参数恢复默认
#define CMD_SELF_TEST    3   // 重新扫描 I2C、自检传感器
#define CMD_CLEAR_FAULT  4   // 清除堵转/急停锁存
#define CMD_SAVE_CONFIG  5   // 参数写入 NVS（掉电保存）

struct __attribute__((packed)) CmdFrame {
    uint8_t head;
    uint8_t cmd;
    uint8_t crc;
};

static_assert(sizeof(CmdFrame) == 3, "CmdFrame 必须为 3 字节");

// ============================================================
// CRC8（多项式 0x07，初值 0x00）—— 与手机端实现必须一致
// 手机端 Kotlin/Swift 参考实现：
//   fun crc8(b: ByteArray, n: Int): Int {
//       var c = 0
//       for (i in 0 until n) {
//           c = c xor (b[i].toInt() and 0xFF)
//           repeat(8) { c = if (c and 0x80 != 0) (c shl 1) xor 0x07 else c shl 1; c = c and 0xFF }
//       }
//       return c
//   }
// ============================================================
inline uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t c = 0x00;
    while (len--) {
        c ^= *data++;
        for (uint8_t i = 0; i < 8; i++) {
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
        }
    }
    return c;
}

// 校验一个控制帧（长度、帧头、CRC 三重检查）
inline bool ctrlFrameValid(const uint8_t* p, size_t n) {
    if (n != sizeof(CtrlFrame)) return false;
    const CtrlFrame* f = reinterpret_cast<const CtrlFrame*>(p);
    if (f->head != HEAD_CTRL) return false;
    if (f->mode > MODE_ESTOP) return false;
    if (f->throttle < -100 || f->throttle > 100) return false;
    if (f->steer    < -100 || f->steer    > 100) return false;
    return crc8(p, n - 1) == f->crc;
}

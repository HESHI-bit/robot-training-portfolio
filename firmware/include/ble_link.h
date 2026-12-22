#pragma once
#include <Arduino.h>
#include "protocol.h"

// ============================================================
// BLE 通信层
// 只做三件事：收发帧、维护连接状态、统计丢帧
// 不做任何控制决策（那是 main 的事），便于单独测试
// ============================================================

struct RemoteCmd {
    int8_t   throttle = 0;
    int8_t   steer    = 0;
    uint8_t  mode     = MODE_STOP;
    uint32_t lastMs   = 0;      // 最后一帧有效指令的时间戳
    uint8_t  seq      = 0;
    uint16_t lostCnt  = 0;      // 序号跳变次数（粗略丢帧统计）
    uint16_t badCnt   = 0;      // CRC/长度错误次数
};

class BleLink {
public:
    using ConfigHandler  = void (*)(const ConfigFrame&);
    using CommandHandler = void (*)(uint8_t cmd);

    void begin(const char* deviceName, ConfigHandler cfgHandler, CommandHandler cmdHandler);

    const RemoteCmd& cmd() const { return cmd_; }
    bool  connected() const;
    bool  everConnected() const { return everConnected_; }

    // 内部补 seq 与 CRC 后发送；未连接时直接返回
    void sendTelemetry(TelemetryFrame& f);

    // App 读取「设备信息」前必须先灌一次值（begin 之后调用）
    void publishInfo(const InfoFrame& f);

    // 参数改动后同步到可读特征，App 才能读回当前值
    void publishConfig(const ConfigFrame& f);

private:
    RemoteCmd cmd_;
    bool everConnected_ = false;
};

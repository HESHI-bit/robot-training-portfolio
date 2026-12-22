#pragma once
#include <Arduino.h>
#include "pin_config.h"

// ============================================================
// 传感器层（当前为骨架 + 电池实测 + 总线自检）
// 摄像头与测距模块留好接口，W3/W4 直接往里填驱动即可
// ============================================================

#define RANGE_INVALID 255   // 遥测里用 255 表示"无效/未装"

struct RangeReading {
    uint8_t front = RANGE_INVALID;
    uint8_t left  = RANGE_INVALID;
    uint8_t right = RANGE_INVALID;
};

class Sensors {
public:
    void begin();

    // 10ms 周期里调用，内部按 100ms 节流
    void update();

    float batteryV();
    uint8_t batteryPct();

    const RangeReading& range() const { return range_; }
    bool tofReady() const { return tofReady_; }
    bool camOnline() const;
    bool imuReady() const { return imuReady_; }

    void i2cScan();

private:
    RangeReading range_;
    bool  tofReady_ = false;
    bool  imuReady_ = false;
    float vbat_ = 0.0f;
    uint32_t lastBatMs_ = 0;
    uint32_t lastCamByteMs_ = 0;
    uint32_t lastScanMs_ = 0;
};

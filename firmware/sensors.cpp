#include "sensors.h"
#include <Wire.h>

// ADC 实测校准系数：用万用表量电池端电压，再除以本模块读数，反复两次取平均
static const float VBAT_CAL = 1.000f;

// 是否启用 HC-SR04（默认关：ECHO 是 5V，必须加分压电阻，否则会打坏 ESP32）
#define USE_HCSR04 0

// 电池检测：当前板子未接分压线，且 PIN_VBAT=GPIO34 在 ESP32-S3 上不是 ADC 脚
// （S3 的 ADC 只有 GPIO1-10，34 被 flash/PSRAM 占用）。接好分压线并改到有效 ADC 脚后再开。
#define USE_BATTERY_SENSE 0

// I2C 总线：当前未接 ToF/OLED/IMU，且 PIN_I2C_SCL=GPIO22 在 ESP32-S3 上不存在
// （S3 只有 GPIO0-21 和 GPIO26-48，没有 22）。接好传感器并改到有效脚后再开。
#define USE_I2C 0

void Sensors::begin() {
    // ---------- 电池检测 ----------
#if USE_BATTERY_SENSE
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT, ADC_11db);   // 量程约 0–3.1V
    pinMode(PIN_VBAT, INPUT);
    batteryV();
#else
    Serial.println("[SEN] battery sense disabled (no divider / GPIO34 not ADC on S3)");
#endif

    // ---------- I2C ----------
#if USE_I2C
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    i2cScan();
#else
    Serial.println("[SEN] I2C disabled (GPIO22 invalid on S3)");
#endif

    // ---------- 摄像头串口（UART1，与 USB 调试口分离） ----------
    // PIN_CAM_RX/TX=GPIO16/17 已被驱动板2 占用（BIN3/PWMC），USE_CAMERA=0 时不初始化
#if USE_CAMERA
    Serial1.begin(115200, SERIAL_8N1, PIN_CAM_RX, PIN_CAM_TX);
    Serial.println("[SEN] UART1 ready for camera @115200");
#else
    Serial.println("[SEN] camera disabled (USE_CAMERA=0)");
#endif

    // ---------- 测距模块（占位） ----------
    // TODO(W3): 接入 VL53L0X
    //   1. 单只：地址固定 0x29，直接 Wire 读写即可
    //   2. 双只：两只都把 XSHUT 拉低，逐个释放并改地址（0x30/0x31）
    //      XSHUT 建议接 PIN_SPARE_1 / PIN_SPARE_2（仅输入脚不能输出，
    //      所以实际要改到普通 GPIO，见 README 的扩展脚说明）
    //   3. 初始化成功后把 tofReady_ 置 true，range_ 才会出现在遥测里
    tofReady_ = false;

#if USE_HCSR04
    pinMode(PIN_SPARE_1, OUTPUT);
    pinMode(PIN_SPARE_2, INPUT);
    digitalWrite(PIN_SPARE_1, LOW);
#endif

    Serial.println("[SEN] init done");
}

void Sensors::update() {
    uint32_t now = millis();

    // 电池每 200ms 采一次，够快也不占 CPU
#if USE_BATTERY_SENSE
    if (now - lastBatMs_ > 200) {
        lastBatMs_ = now;
        vbat_ = batteryV();
    }
#endif

    // 摄像头心跳：2 秒内收到过字节就算在线
#if USE_CAMERA
    while (Serial1.available()) {
        Serial1.read();
        lastCamByteMs_ = now;
    }
#endif

    // 测距：接上驱动后在这里更新 range_（保持 100ms 以内）
    if (tofReady_) {
        // range_.front = vl53ReadCm(0);
        // range_.left  = vl53ReadCm(1);
        // range_.right = vl53ReadCm(2);
    }
}

float Sensors::batteryV() {
#if USE_BATTERY_SENSE
    uint32_t acc = 0;
    for (int i = 0; i < 8; i++) acc += analogRead(PIN_VBAT);
    float raw = acc / 8.0f;
    return raw / 4095.0f * 3.3f * VBAT_DIV * VBAT_CAL;
#else
    // 未接分压线：返回满电值，让低压保护旁路（真实电压由接线保证，不靠软件检测）
    return 12.0f;
#endif
}

uint8_t Sensors::batteryPct() {
    float v = vbat_;
    if (v <= VBAT_MIN_V) return 0;
    if (v >= VBAT_MAX_V) return 100;
    return (uint8_t)((v - VBAT_MIN_V) / (VBAT_MAX_V - VBAT_MIN_V) * 100.0f);
}

bool Sensors::camOnline() const {
    return (millis() - lastCamByteMs_) < 2000 && lastCamByteMs_ != 0;
}

void Sensors::i2cScan() {
    Serial.print("[I2C] scanning...");
    uint8_t found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf(" 0x%02X", addr);
            found++;
        }
    }
    if (found == 0) Serial.print(" (none)");
    Serial.println();
}

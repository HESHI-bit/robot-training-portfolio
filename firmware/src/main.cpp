#include <Arduino.h>
#include "pin_config.h"
#include "protocol.h"
#include "drive.h"
#include "ble_link.h"
#include "sensors.h"

// ============================================================
// 主控：安全链 + 100Hz 控制 + 20Hz 遥测 + 串口调试
//
// 安全优先级（高 -> 低）：
//   欠压 > 急停 > 通信超时 > 堵转 > 主动停车 > 正常行驶
// 任何一条触发，电机立即进入"断电滑行"，不做软着陆
// ============================================================

static Drive   drive;
static BleLink ble;
static Sensors sensors;

static DriveTuning g_tuning;

static uint32_t s_tickMs  = 0;
static uint32_t s_telemMs = 0;
static bool     s_estop   = false;     // 急停锁存，必须显式 STOP 才解除
static bool     s_lastStall = false;

// 串口调试覆盖（不走蓝牙也能测电机，W2 台架必用）
static bool     s_ovActive = false;
static int8_t   s_ovThr = 0;
static int8_t   s_ovSteer = 0;
static uint32_t s_ovMs = 0;

// ============================================================
// Tuning <-> 配置帧 互转（App 读写参数都走这里）
// ============================================================
static ConfigFrame toConfigFrame() {
    ConfigFrame c{};
    c.head   = HEAD_CONFIG;
    c.maxRpm = (uint8_t)lroundf(g_tuning.maxRpm);
    c.accRpm = (uint8_t)lroundf(g_tuning.accRpmPerSec);
    c.pwmCap = (uint8_t)lroundf(g_tuning.pwmCapPct);
    c.kp_x10 = (uint8_t)lroundf(g_tuning.kp * 10.0f);
    c.ki_x10 = (uint8_t)lroundf(g_tuning.ki * 10.0f);
    return c;
}

// ============================================================
// 配置帧回调：手机现场改参数，立即生效并回写可读特征
// ============================================================
static void onConfigFrame(const ConfigFrame& c) {
    uint8_t maxRpm = c.maxRpm, acc = c.accRpm, cap = c.pwmCap;

    if (maxRpm >= 5 && maxRpm <= (uint8_t)MOTOR_NOLOAD_RPM) g_tuning.maxRpm = maxRpm;
    if (acc    >= 5 && acc    <= 60)  g_tuning.accRpmPerSec = acc;
    if (cap    >= 20 && cap   <= 100) g_tuning.pwmCapPct    = cap;
    g_tuning.kp = c.kp_x10 / 10.0f;
    g_tuning.ki = c.ki_x10 / 10.0f;

    drive.setTuning(g_tuning);
    ble.publishConfig(toConfigFrame());      // 让 App 能读回"实际生效"的值
    Serial.printf("[CFG] maxRpm=%.0f acc=%.0f cap=%.0f kp=%.2f ki=%.2f\n",
                  g_tuning.maxRpm, g_tuning.accRpmPerSec,
                  g_tuning.pwmCapPct, g_tuning.kp, g_tuning.ki);
}

// ============================================================
// 命令帧回调：一次性动作
// ============================================================
static void onCommand(uint8_t cmd) {
    switch (cmd) {
    case CMD_CLEAR_ODOM:
        drive.resetOdometer();
        Serial.println("[CMD] odometer cleared");
        break;
    case CMD_RESET_CONFIG:
        g_tuning = DriveTuning();
        drive.setTuning(g_tuning);
        ble.publishConfig(toConfigFrame());
        Serial.println("[CMD] config reset to default");
        break;
    case CMD_SELF_TEST:
        sensors.i2cScan();
        Serial.println("[CMD] self test done");
        break;
    case CMD_CLEAR_FAULT:
        s_estop = false;
        drive.clearStall();
        Serial.println("[CMD] fault latches cleared");
        break;
    case CMD_SAVE_CONFIG:
        Serial.println("[CMD] save not implemented (NVS TODO)");
        break;
    default:
        Serial.printf("[CMD] unknown command %u\n", cmd);
        break;
    }
}

// ============================================================
// 串口命令（非阻塞）
//   S            停车
//   T <thr> <st> 直接给油门/转向，1 秒后自动失效（防忘记）
//   E            打印编码器原始计数与转速
//   V            打印电池电压
//   ?            帮助
// ============================================================
static char s_line[48];
static uint8_t s_lineLen = 0;

static void handleSerial() {
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\r') continue;
        if (ch == '\n') {
            s_line[s_lineLen] = '\0';
            s_lineLen = 0;
            if (s_line[0] == '\0') continue;

            char cmd = toupper(s_line[0]);
            if (cmd == 'S') {
                s_ovActive = false;
                s_estop = false;
                drive.clearStall();
                drive.stop();
                Serial.println("[CMD] STOP");
            } else if (cmd == 'T') {
                int a = 0, b = 0;
                if (sscanf(s_line + 1, "%d %d", &a, &b) == 2) {
                    s_ovThr = constrain(a, -100, 100);
                    s_ovSteer = constrain(b, -100, 100);
                    s_ovActive = true;
                    s_ovMs = millis();
                    Serial.printf("[CMD] T %d %d\n", s_ovThr, s_ovSteer);
                } else {
                    Serial.println("[CMD] usage: T <throttle> <steer>");
                }
            } else if (cmd == 'E') {
                Serial.printf("[ENC] L raw=%ld rpm=%.2f | R raw=%ld rpm=%.2f | dist=%.3fm\n",
                              (long)drive.rawL(), drive.rpmL(),
                              (long)drive.rawR(), drive.rpmR(),
                              drive.distanceM());
            } else if (cmd == 'V') {
                Serial.printf("[BAT] %.2f V (%d%%)\n",
                              sensors.batteryV(), (int)sensors.batteryPct());
            } else if (cmd == '?' || cmd == 'H') {
                Serial.println("[HELP] S=stop  T<thr> <steer>=drive 1s  E=encoder  V=battery");
            } else {
                Serial.println("[CMD] unknown, send ? for help");
            }
        } else if (s_lineLen < sizeof(s_line) - 1) {
            s_line[s_lineLen++] = ch;
        }
    }
}

// ============================================================
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== Track-B Magnetic Wall-Climbing Chassis ===");
    Serial.printf("ENC %.0f CPR/rev, wheel %.0f mm, rated %.0f rpm\n",
                  ENC_CPR_SINGLE, WHEEL_DIA_M * 1000.0f, MOTOR_RATED_RPM);

    // 顺序很重要：先让驱动进入安全状态，再开通信
    drive.begin();
    drive.setTuning(g_tuning);
    Serial.println("[DRV] motors disabled (STBY low)");

    sensors.begin();

    char name[24];
    snprintf(name, sizeof(name), "MagBot-%02X%02X",
             (uint8_t)(ESP.getEfuseMac() >> 8), (uint8_t)ESP.getEfuseMac());
    ble.begin(name, onConfigFrame, onCommand);

    // 连接前就把设备信息与当前参数灌进只读特征，App 一连上即可读
    InfoFrame info{};
    info.protoVer    = PROTO_VERSION;
    info.fwMajor     = FW_VERSION_MAJOR;
    info.fwMinor     = FW_VERSION_MINOR;
    info.wheelDia_mm = (uint8_t)(WHEEL_DIA_M * 1000.0f);
    info.encPpr      = (uint8_t)ENC_PPR;
    info.gearRatio   = (uint16_t)GEAR_RATIO;
    info.cprSingle   = (uint16_t)ENC_CPR_SINGLE;
    info.maxRpm      = (uint8_t)lroundf(g_tuning.maxRpm);
    info.pwmCapPct   = (uint8_t)lroundf(g_tuning.pwmCapPct);
    if (sensors.tofReady()) info.sensorBits |= (1u << SENSOR_TOF);
    if (sensors.imuReady()) info.sensorBits |= (1u << SENSOR_IMU);
    ble.publishInfo(info);
    ble.publishConfig(toConfigFrame());

    s_tickMs = millis();
    s_telemMs = s_tickMs;
    Serial.println("[SYS] ready. send ? for serial commands");
}

// ============================================================
void loop() {
    uint32_t now = millis();
    handleSerial();
    sensors.update();

    // ---------- 100Hz 控制 ----------
    if (now - s_tickMs >= 10) {
        float dt = (now - s_tickMs) / 1000.0f;
        s_tickMs = now;

        const RemoteCmd& rc = ble.cmd();

        // 1) 采集指令：串口覆盖优先，其次蓝牙
        int8_t  thr   = 0;
        int8_t  steer = 0;
        uint8_t mode  = MODE_STOP;

        if (s_ovActive) {
            if (now - s_ovMs < 1000) {
                thr = s_ovThr; steer = s_ovSteer; mode = MODE_RUN;
            } else {
                s_ovActive = false;          // 超时自动失效
            }
        } else if (ble.connected()) {
            thr = rc.throttle; steer = rc.steer; mode = rc.mode;
        }

        // 2) 急停锁存
        if (mode == MODE_ESTOP) {
            if (!s_estop) Serial.println("[SAFE] E-STOP latched");
            s_estop = true;
        } else if (mode == MODE_STOP) {
            s_estop = false;
        }

        // 3) 故障判定
        float vbat = sensors.batteryV();
        bool lowBat    = vbat < VBAT_MIN_V;
        bool linkFault = ble.connected() && ((now - rc.lastMs) > LINK_TIMEOUT_MS);
        bool stall     = drive.stall();
        bool fault     = s_estop || lowBat || linkFault || stall;

        // 4) 执行
        if (fault) {
            drive.stop();
            if (stall && !s_lastStall) Serial.println("[SAFE] STALL -> stop");
            if (lowBat)                Serial.printf("[SAFE] LOW BATTERY %.2fV -> stop\n", vbat);
            if (linkFault)             Serial.println("[SAFE] LINK TIMEOUT -> stop");
        } else if (mode == MODE_RUN && (thr != 0 || steer != 0)) {
            drive.update(dt, thr, steer);
        } else {
            drive.update(dt, 0, 0);      // 主动停车走斜坡，不硬切
            drive.clearStall();
        }
        s_lastStall = stall;
    }

    // ---------- 20Hz 遥测 ----------
    if (now - s_telemMs >= 50) {
        s_telemMs = now;

        TelemetryFrame f;
        memset(&f, 0, sizeof(f));

        const RemoteCmd& rc = ble.cmd();
        float vbat = sensors.batteryV();

        if (drive.rpmL() != 0.0f || drive.rpmR() != 0.0f)       f.flags |= (1u << FLAG_RUNNING);
        if (vbat < VBAT_MIN_V)                                  f.flags |= (1u << FLAG_LOWBAT);
        if (drive.stall())                                      f.flags |= (1u << FLAG_STALL);
        if (ble.connected() && (millis() - rc.lastMs) > LINK_TIMEOUT_MS)
                                                                f.flags |= (1u << FLAG_LINKLOST);
        if (s_estop)                                            f.flags |= (1u << FLAG_ESTOP);
        if (sensors.tofReady())                                 f.flags |= (1u << FLAG_TOF_OK);
        if (sensors.camOnline())                                f.flags |= (1u << FLAG_CAM_OK);
        if (sensors.imuReady())                                 f.flags |= (1u << FLAG_IMU_OK);
        if (drive.encoderAlive())                               f.flags |= (1u << FLAG_ENC_OK);

        f.rpmL_x10 = (int16_t)lroundf(drive.rpmL() * 10.0f);
        f.rpmR_x10 = (int16_t)lroundf(drive.rpmR() * 10.0f);
        f.vbat_mV  = (uint16_t)(vbat * 1000.0f);

        const RangeReading& r = sensors.range();
        f.distF = r.front;
        f.distL = r.left;
        f.distR = r.right;

        ble.sendTelemetry(f);
    }
}

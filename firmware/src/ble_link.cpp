#include "ble_link.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <string.h>

// ============================================================
// UUID 规划
// 采用 16bit 短 UUID 挂在标准基址上，手机端只需记 A100~A103 四位
// ============================================================
static const char* UUID_SVC  = "0000A100-0000-1000-8000-00805F9B34FB";
static const char* UUID_CTRL = "0000A101-0000-1000-8000-00805F9B34FB"; // 写：控制帧
static const char* UUID_TELE = "0000A102-0000-1000-8000-00805F9B34FB"; // 通知：遥测帧
static const char* UUID_CFG  = "0000A103-0000-1000-8000-00805F9B34FB"; // 读写：参数配置帧
static const char* UUID_INFO = "0000A104-0000-1000-8000-00805F9B34FB"; // 读：设备信息帧
static const char* UUID_CMD  = "0000A105-0000-1000-8000-00805F9B34FB"; // 写：命令帧

// ---------- 模块内状态（单实例） ----------
static RemoteCmd           s_cmd;
static volatile bool       s_connected = false;
static bool                s_everConnected = false;
static BLECharacteristic*  s_tele = nullptr;
static BLECharacteristic*  s_info = nullptr;
static BLECharacteristic*  s_cfg  = nullptr;
static BleLink::ConfigHandler  s_cfgHandler = nullptr;
static BleLink::CommandHandler s_cmdHandler = nullptr;
static uint8_t             s_seqOut = 0;

// ---------- 服务器事件 ----------
class ServerCb : public BLEServerCallbacks {
    void onConnect(BLEServer*) override {
        s_connected = true;
        s_everConnected = true;
        // 新连接先把指令清零，避免沿用上一部手机的油门
        s_cmd.throttle = 0;
        s_cmd.steer = 0;
        s_cmd.mode = MODE_STOP;
        Serial.println("[BLE] connected");
    }
    void onDisconnect(BLEServer* server) override {
        s_connected = false;
        // 断连立即回到停止状态（安全兜底，与超时检测互为冗余）
        s_cmd.throttle = 0;
        s_cmd.steer = 0;
        s_cmd.mode = MODE_STOP;
        Serial.println("[BLE] disconnected, cmd cleared");
        server->startAdvertising();
    }
};

// ---------- 控制帧写入 ----------
class CtrlCb : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* ch) override {
        uint8_t* d = ch->getData();
        size_t   n = ch->getLength();

        if (!ctrlFrameValid(d, n)) {
            s_cmd.badCnt++;
            return;
        }

        const CtrlFrame* f = reinterpret_cast<const CtrlFrame*>(d);

        // 序号连续性：只做统计，不因丢帧拒绝本帧
        if ((uint8_t)(s_cmd.seq + 1) != f->seq) s_cmd.lostCnt++;
        s_cmd.seq = f->seq;

        s_cmd.mode     = f->mode;
        s_cmd.throttle = f->throttle;
        s_cmd.steer    = f->steer;
        s_cmd.lastMs   = millis();
    }
};

// ---------- 配置帧写入 ----------
class CfgCb : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* ch) override {
        uint8_t* d = ch->getData();
        size_t   n = ch->getLength();
        if (n != sizeof(ConfigFrame)) return;

        const ConfigFrame* f = reinterpret_cast<const ConfigFrame*>(d);
        if (f->head != HEAD_CONFIG) return;
        if (crc8(d, n - 1) != f->crc) return;
        if (s_cfgHandler) s_cfgHandler(*f);
    }
};

// ---------- 命令帧写入（一次性动作） ----------
class CmdCb : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* ch) override {
        uint8_t* d = ch->getData();
        size_t   n = ch->getLength();
        if (n != sizeof(CmdFrame)) return;

        const CmdFrame* f = reinterpret_cast<const CmdFrame*>(d);
        if (f->head != HEAD_CMD) return;
        if (crc8(d, n - 1) != f->crc) return;
        if (s_cmdHandler) s_cmdHandler(f->cmd);
    }
};

// ============================================================
void BleLink::begin(const char* deviceName, ConfigHandler cfgHandler,
                    CommandHandler cmdHandler) {
    s_cfgHandler = cfgHandler;
    s_cmdHandler = cmdHandler;

    BLEDevice::init(deviceName);
    BLEDevice::setPower(ESP_PWR_LVL_P9);       // 最大发射功率，室内够用

    BLEServer* server = BLEDevice::createServer();
    server->setCallbacks(new ServerCb());

    BLEService* svc = server->createService(UUID_SVC);

    // 控制：手机写，不需要应答（WRITE_NR 延迟更低，下一帧自然覆盖）
    BLECharacteristic* ctrl = svc->createCharacteristic(
        UUID_CTRL,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    ctrl->setCallbacks(new CtrlCb());

    // 遥测：小车 notify
    s_tele = svc->createCharacteristic(
        UUID_TELE,
        BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
    s_tele->addDescriptor(new BLE2902());

    // 配置：现场调参，可读可写（App 连上先读一次，显示当前参数）
    s_cfg = svc->createCharacteristic(
        UUID_CFG,
        BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_WRITE_NR);
    s_cfg->setCallbacks(new CfgCb());

    // 设备信息：只读，App 用来算速度和判断协议兼容
    s_info = svc->createCharacteristic(UUID_INFO, BLECharacteristic::PROPERTY_READ);

    // 命令：一次性动作（清零里程、恢复默认、自检…）
    BLECharacteristic* cmdCh = svc->createCharacteristic(
        UUID_CMD,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    cmdCh->setCallbacks(new CmdCb());

    svc->start();

    BLEAdvertising* adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(UUID_SVC);
    adv->setScanResponse(true);
    adv->setMinPreferred(0x06);   // 提示手机用较快的连接间隔
    adv->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    Serial.printf("[BLE] advertising as \"%s\"\n", deviceName);
}

bool BleLink::connected() const { return s_connected; }

void BleLink::sendTelemetry(TelemetryFrame& f) {
    if (!s_connected || s_tele == nullptr) return;
    f.head = HEAD_TELEM;
    f.seq  = s_seqOut++;
    f.crc  = crc8(reinterpret_cast<uint8_t*>(&f), sizeof(f) - 1);
    s_tele->setValue(reinterpret_cast<uint8_t*>(&f), sizeof(f));
    s_tele->notify();
}

// ---------- 只读特征：设备信息 ----------
void BleLink::publishInfo(const InfoFrame& f) {
    if (s_info == nullptr) return;
    InfoFrame c = f;
    c.head = HEAD_INFO;
    c.crc  = crc8(reinterpret_cast<uint8_t*>(&c), sizeof(c) - 1);
    s_info->setValue(reinterpret_cast<uint8_t*>(&c), sizeof(c));
}

// ---------- 读写特征：当前参数 ----------
void BleLink::publishConfig(const ConfigFrame& f) {
    if (s_cfg == nullptr) return;
    ConfigFrame c = f;
    c.head = HEAD_CONFIG;
    c.crc  = crc8(reinterpret_cast<uint8_t*>(&c), sizeof(c) - 1);
    s_cfg->setValue(reinterpret_cast<uint8_t*>(&c), sizeof(c));
}

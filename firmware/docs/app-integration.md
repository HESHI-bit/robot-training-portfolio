# 手机端（微信小程序）对接指南

> 对应固件：`D:\magbot\firmware`　协议版本 0x01　固件 0.2
> 服务端实现见 `src/ble_link.cpp`，帧定义见 `include/protocol.h`

---

## 1. 连接流程（七步，顺序不能乱）

```js
// ① 打开蓝牙适配器
wx.openBluetoothAdapter()

// ② 开始搜索，按服务 UUID 过滤（只找我们的车，不列一堆无关设备）
wx.startBluetoothDevicesDiscovery({
  services: ['0000A100-0000-1000-8000-00805F9B34FB'],
  allowDuplicatesKey: false
})

// ③ 拿到设备
wx.onBluetoothDeviceFound(res => {
  const d = res.devices.find(x => x.name && x.name.startsWith('MagBot-'))
  if (d) { /* 记下 d.deviceId 和 d.name */ }
})

// ④ 连接（连接后必须停止搜索，否则安卓会连不上）
wx.stopBluetoothDevicesDiscovery()
wx.createBLEConnection({ deviceId })

// ⑤ 开通知（不开这一步，遥测一条都收不到）
wx.notifyBLECharacteristicValueChange({
  deviceId,
  serviceId:  '0000A100-0000-1000-8000-00805F9B34FB',
  characteristicId: '0000A102-0000-1000-8000-00805F9B34FB',
  state: true
})

// ⑥ 注册接收回调
wx.onBLECharacteristicValueChange(onNotify)

// ⑦ 读设备信息 + 读当前参数（各一次就够）
wx.readBLECharacteristicValue({ deviceId, serviceId, characteristicId: UUID.info })
wx.readBLECharacteristicValue({ deviceId, serviceId, characteristicId: UUID.cfg })
```

**第 ⑤ 步是最容易漏的**：不调 `notifyBLECharacteristicValueChange` 就等于没订阅，界面上会一直显示"已连接但没数据"。

---

## 2. UUID 常量

```js
const UUID = {
  svc:  '0000A100-0000-1000-8000-00805F9B34FB',
  ctrl: '0000A101-0000-1000-8000-00805F9B34FB', // 写：控制
  tele: '0000A102-0000-1000-8000-00805F9B34FB', // 通知：遥测
  cfg:  '0000A103-0000-1000-8000-00805F9B34FB', // 读写：参数
  info: '0000A104-0000-1000-8000-00805F9B34FB', // 读：设备信息
  cmd:  '0000A105-0000-1000-8000-00805F9B34FB', // 写：命令
};
```

小程序里 UUID **必须小写**，大写会报 `10005 no service`。

---

## 3. CRC8（必须和固件完全一致）

```js
function crc8(bytes, len) {
  let c = 0;
  for (let i = 0; i < len; i++) {
    c ^= bytes[i];
    for (let b = 0; b < 8; b++) {
      c = (c & 0x80) ? (((c << 1) ^ 0x07) & 0xFF) : ((c << 1) & 0xFF);
    }
  }
  return c;
}
```

多项式 `0x07`、初值 `0x00`、不取反、不异或输出。**四个参数错一个，车就永远不动**，而且不报错——只是每帧都被丢弃。

### 用测试向量自检

写完先别急着连车，在浏览器控制台里跑一遍，对得上再往下做：

| 场景 | 帧内容（不含 CRC） | 正确 CRC |
|---|---|---|
| 前进 50% | `A5 00 01 32 00` | **`0xA6`** |
| 停车 | `A5 01 00 00 00` | **`0x08`** |
| 原地右转 | `A5 02 01 00 32` | **`0xC7`** |
| 后退 30% | `A5 03 01 E2 00` | **`0x26`** |
| 命令：里程清零 | `A8 01` | **`0xB7`** |

对不上就是算法实现有问题（最常见是左移后忘了 `& 0xFF`，JS 里会变成 32 位整数）。

---

## 4. 打包控制帧

```js
function buildCtrl(seq, mode, throttle, steer) {
  const b = new Uint8Array(6);
  b[0] = 0xA5;
  b[1] = seq & 0xFF;
  b[2] = mode;              // 0 停 / 1 行驶 / 2 急停
  b[3] = throttle & 0xFF;   // 负数用 & 0xFF 转成补码
  b[4] = steer & 0xFF;
  b[5] = crc8(b, 5);
  return b.buffer;
}
```

`throttle` / `steer` 是 −100…100 的整数。JS 没有 int8，写负数时必须 `& 0xFF`，否则 `writeBLECharacteristicValue` 会收到负数直接报错。

---

## 5. 解析遥测帧

```js
function parseTele(buf) {
  const bytes = new Uint8Array(buf);
  const d = new DataView(buf);

  if (bytes.length !== 14) return null;
  if (d.getUint8(0) !== 0x5A) return null;
  if (crc8(bytes, 13) !== d.getUint8(13)) return null;   // 坏帧直接丢

  const flags = d.getUint16(2, true);                    // true = 小端

  return {
    seq:    d.getUint8(1),
    flags,
    running: !!(flags & (1 << 0)),
    lowbat:  !!(flags & (1 << 1)),
    stall:   !!(flags & (1 << 2)),
    timeout: !!(flags & (1 << 3)),
    estop:   !!(flags & (1 << 4)),
    encOk:   !!(flags & (1 << 8)),
    rpmL:  d.getInt16(4, true) / 10,
    rpmR:  d.getInt16(6, true) / 10,
    vbat:  d.getUint16(8, true) / 1000,
    distF: d.getUint8(10),   // 255 = 无效
    distL: d.getUint8(11),
    distR: d.getUint8(12),
  };
}
```

**`getUint16(offset, true)` 的第二个参数必须传 `true`（小端）**，ESP32 是小端架构。不传会读成 0 或者天文数字。

---

## 6. 解析设备信息帧

```js
function parseInfo(buf) {
  const d = new DataView(buf);
  if (d.byteLength !== 14 || d.getUint8(0) !== 0xA7) return null;
  return {
    protoVer:  d.getUint8(1),
    fw:        `${d.getUint8(2)}.${d.getUint8(3)}`,
    wheelDia:  d.getUint8(4),        // mm
    encPpr:    d.getUint8(5),
    gearRatio: d.getUint16(6, true),
    cpr:       d.getUint16(8, true), // 单相脉冲/输出轴转
    maxRpm:    d.getUint8(10),
    pwmCap:    d.getUint8(11),
    sensors:   d.getUint8(12),
  };
}
```

**拿它把 rpm 换算成 cm/s**（不要在 App 里硬编码 62mm）：

```js
const cmPerSec = rpm * Math.PI * info.wheelDia / 60 / 10;
```

这样改型换 75mm 轮子时，App 一行都不用改。

---

## 7. 发送命令

```js
function sendCmd(cmd) {
  const b = new Uint8Array(3);
  b[0] = 0xA8;
  b[1] = cmd;
  b[2] = crc8(b, 2);
  wx.writeBLECharacteristicValue({
    deviceId, serviceId: UUID.svc,
    characteristicId: UUID.cmd,
    value: b.buffer,
    writeType: 'writeNoResponse'
  });
}
// sendCmd(1) 里程清零  sendCmd(2) 恢复默认  sendCmd(3) 自检  sendCmd(4) 清故障
```

---

## 8. 20Hz 控制循环

```js
let seq = 0, timer = null;

function startControl(getInput) {
  timer = setInterval(() => {
    const { mode, throttle, steer } = getInput();
    wx.writeBLECharacteristicValue({
      deviceId, serviceId: UUID.svc,
      characteristicId: UUID.ctrl,
      value: buildCtrl(seq++, mode, throttle, steer),
      writeType: 'writeNoResponse',
      fail: () => {}          // 丢一帧无所谓，别打断循环
    });
  }, 50);                     // 20Hz，与固件设计一致
}

function stopControl() {
  if (timer) { clearInterval(timer); timer = null; }
  // 松手必须先发一帧停车，再停定时器
  wx.writeBLECharacteristicValue({
    deviceId, serviceId: UUID.svc, characteristicId: UUID.ctrl,
    value: buildCtrl(seq++, 0, 0, 0), writeType: 'writeNoResponse'
  });
}
```

**松手时先发停车帧再 clearInterval**，否则最后一帧可能是"前进 80%"，车会一直跑到 500ms 超时才停。

---

## 9. 六个必踩的坑

| 现象 | 原因 | 处理 |
|---|---|---|
| 连上但没数据 | 没调 `notifyBLECharacteristicValueChange` | 补第 ⑤ 步 |
| 车完全不动 | CRC 算法不一致 | 用第 3 节的测试向量比对，`A5 00 01 32 00` 应为 `0xA6` |
| 车速乱跳 | `getUint16` 忘了传 `true` | 全改小端 |
| 写负数报错 | `throttle` 没做 `& 0xFF` | 补上 |
| 断开后车还在跑 | 没发停车帧就停了定时器 | 见第 8 节 |
| 安卓连不上 | 连接前没 `stopBluetoothDevicesDiscovery` | 补上 |

---

## 10. 联调顺序

1. **先只做连接**：能扫到 `MagBot-XXXX`、能连上、能看到 5 个特征
2. **再只读**：读 A104 打印设备信息，读 A103 打印参数
3. **再只收**：开通知，看遥测帧能不能每 50ms 来一条
4. **最后才发**：先发 `mode=0`（停车），确认车不动也不报错，再发 `mode=1, thr=10` 小油门

**别一上来就推满油门联调**——先确认链路通，再确认方向对，最后才加速度。

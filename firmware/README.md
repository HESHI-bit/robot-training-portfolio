# 赛道B 磁吸底盘固件（ESP32 + TB6612 + JGB37-520）

对应《学生实训手册 V1.0》7.3 节 W2 要求：**电机正反转、编码器读数、通信超时停车、堵转电流核查**。

## 目录

```
firmware/
├── platformio.ini
├── include/
│   ├── pin_config.h    引脚与机械常量（改轮径/减速比只改这里）
│   ├── protocol.h      蓝牙协议帧定义 + CRC8
│   ├── drive.h         驱动层接口
│   ├── ble_link.h      通信层接口
│   └── sensors.h       传感器层接口
└── src/
    ├── drive.cpp       TB6612 + 编码器 + 速度环 + 堵转判断
    ├── ble_link.cpp    BLE GATT 服务
    ├── sensors.cpp     电池 / I2C 扫描 / 摄像头串口
    └── main.cpp        安全链 + 100Hz 控制 + 20Hz 遥测
```

## 接线表（ESP32-S3-DevKitC N16R8，v4）

| 功能 | ESP32-S3 | TB6612 / 外设 | 备注 |
|---|---|---|---|
| 左轮 PWM | GPIO12 | PWMA | 20kHz / 10bit |
| 左轮方向 | GPIO14 / 13 | AIN1 / AIN2 | |
| 右轮 PWM | GPIO9 | PWMB | |
| 右轮方向 | GPIO11 / 10 | BIN1 / BIN2 | |
| 驱动使能 | GPIO6 | STBY | 上电默认拉低 |
| 左编码器 | GPIO38 / 39 | A / B | 避开 PSRAM（GPIO33-37 占用） |
| 右编码器 | GPIO40 / 41 | A / B | |
| 电池检测 | GPIO34 | 分压中点 | 100k:20k，只能输入 |
| I2C | GPIO21 / 22 | SDA / SCL | ToF / OLED / IMU |
| 摄像头 | GPIO17 / 16 | TX / RX | UART1 @115200 |

> v3 修正：编码器原分配在 GPIO35/36/37 会读到 PSRAM 随机电平，已挪到 38-41。

**供电**：3S 锂电 → TB6612 VM（≤13.5V）；ESP32 由 5V BUCK 供电；**所有 GND 必须共地**。

**编码器线序（6 线）**：红=电机+、白=电机−、蓝=编码器 3.3V、黑=编码器 GND、黄=A、绿=B。
⚠️ 红和蓝都是"电源+"，接反会把 12V 灌进霍尔，直接烧编码器。上电前用万用表确认。

## 编译与上传

VSCode 装 PlatformIO IDE 插件 → 打开 `firmware/` 目录 → 右下角选 `esp32s3dev`（板型 esp32s3box）→ Upload。

## 台架测试顺序（不要跳）

| 步骤 | 操作 | 通过判据 |
|---|---|---|
| 1 | 拔掉电机，只上逻辑电 | 串口打印 `motors disabled`；STBY 为低 |
| 2 | 串口发 `T 20 0` | 左右轮同向慢转；反转则改 `drive.cpp` 的 `DIR_SIGN` |
| 3 | 串口发 `E`，手转一圈 | 单轮计数增量 ≈ **2970**（±5%） |
| 4 | 蓝牙连上，App 发前进 | 与串口 `T` 行为一致 |
| 5 | 关掉 App / 走远断开 | **≤0.5s 内停车**，串口打印 `LINK TIMEOUT` |
| 6 | 堵住轮子 1s | 串口打印 `STALL -> stop`，电流回落 |
| 7 | 稳压电源限流 1.0A，堵转 2s | 记录实际堵转电流，核对 TB6612 能力 |

第 7 步是手册明确要求的"核查驱动器能否承受实际电机堵转电流"。JGB37-520 270 档标称堵转 2.4A，**超过 TB6612 连续 1.2A**，必须记下实测值并写进 BOM 风险栏。

## 蓝牙协议

设备名 `MagBot-XXXX`（MAC 末两字节），服务 `A100`。

| 特征 | UUID 短号 | 属性 | 方向 |
|---|---|---|---|
| 控制 | A101 | Write / WriteNR | 手机 → 车 |
| 遥测 | A102 | Notify | 车 → 手机 |
| 配置 | A103 | **Read** / Write / WriteNR | 双向 |
| 设备信息 | A104 | Read | 车 → 手机 |
| 命令 | A105 | Write / WriteNR | 手机 → 车 |

完整 UUID 为 `0000A10x-0000-1000-8000-00805F9B34FB`。

### 控制帧（6 字节，建议 20Hz）

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | 0xA5 |
| 1 | u8 | seq，0–255 循环 |
| 2 | u8 | mode：0 停 / 1 行驶 / 2 急停 |
| 3 | i8 | throttle −100…100 |
| 4 | i8 | steer −100…100（正=右转） |
| 5 | u8 | CRC8(0…4) |

差速混合在车上做：`左 = throttle + steer`，`右 = throttle − steer`。手机端不需要知道轮距。

### 遥测帧（14 字节，20Hz）

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | 0x5A |
| 1 | u8 | seq |
| 2–3 | u16 | flags 位图 |
| 4–5 | i16 | 左轮 rpm ×10 |
| 6–7 | i16 | 右轮 rpm ×10 |
| 8–9 | u16 | 电池 mV |
| 10–12 | u8×3 | 前/左/右距离 cm，255=无效 |
| 13 | u8 | CRC8(0…12) |

flags：bit0 运行、bit1 低压、bit2 堵转、bit3 通信超时、bit4 急停、bit5 ToF、bit6 摄像头、bit7 IMU、bit8 编码器有脉冲。

### 配置帧（7 字节，可选）

`0xA6 | maxRpm | accRpm | pwmCap% | kp×10 | ki×10 | CRC8`

例：`A6 1C 1C 3C 08 28 61` → 28rpm、加速度 28rpm/s、占空比上限 60%、Kp=0.8、Ki=4.0。
（最后一字节 `0x61` 是前 6 字节的 CRC8，改任何一个参数都要重算。）

### 设备信息帧（14 字节，只读，连接后读一次）

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | 0xA7 |
| 1 | u8 | 协议版本，当前 0x01 |
| 2–3 | u8×2 | 固件主/次版本 |
| 4 | u8 | 轮径 mm |
| 5 | u8 | 编码器线数（电机轴） |
| 6–7 | u16 | 减速比 |
| 8–9 | u16 | 单相脉冲/输出轴转 |
| 10 | u8 | 指令上限转速 |
| 11 | u8 | 占空比上限 % |
| 12 | u8 | 传感器位图：bit0 ToF、bit1 摄像头、bit2 IMU、bit3 INA219 |
| 13 | u8 | CRC8(0…12) |

App 用第 4、8 字节把遥测里的 rpm 换算成 cm/s，**不要硬编码轮径**——改型换轮后 App 不用重编。

### 命令帧（3 字节，一次性动作）

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | 0xA8 |
| 1 | u8 | 命令字 |
| 2 | u8 | CRC8(0…1) |

| 命令字 | 含义 |
|---|---|
| 1 | 里程清零 |
| 2 | 参数恢复默认 |
| 3 | 传感器自检（重扫 I2C） |
| 4 | 清除堵转/急停锁存 |
| 5 | 参数存 NVS（待实现） |

### CRC8

多项式 `0x07`，初值 `0x00`，不取反、不异或输出。

```kotlin
fun crc8(b: ByteArray, n: Int): Int {
    var c = 0
    for (i in 0 until n) {
        c = c xor (b[i].toInt() and 0xFF)
        repeat(8) { c = if (c and 0x80 != 0) ((c shl 1) xor 0x07) and 0xFF else (c shl 1) and 0xFF }
    }
    return c
}
```

## 手机端要点

- **Android**：`BluetoothGatt`，连上后先 `requestConnectionPriority(CONNECTION_PRIORITY_HIGH)`，再 `setCharacteristicNotification` + 写 `2902` 描述符开启通知。
- **iOS**：CoreBluetooth，注意 characteristic 的 `properties.contains(.notify)`。
- **微信小程序**：`wx.createBLEConnection` → `notifyBLECharacteristicValueChange` → `writeBLECharacteristicValue`；小程序只支持 BLE，这也是本项目选 BLE 而非经典串口的原因。
- 帧长都 ≤20 字节，**不需要协商 MTU**，省掉一大类兼容问题。
- 控制帧用 WriteNR（无应答），丢一帧由下一帧覆盖，比等 ACK 更稳。

## 扩展位

| 位置 | 用途 | 注意 |
|---|---|---|
| GPIO35/36/39 | 限位、霍尔、超声回波 | **仅输入**，无内部上拉 |
| GPIO4 已用 | 右编码器 B 相 | 若要挪，避开 0/2/12/15 |
| UART1 | 摄像头 | 与 USB 调试口独立，可同时看日志 |
| I2C | ToF / OLED / IMU | 400kHz，VL53L0X 默认 0x29 |

双 VL53L0X 需要 XSHUT 分时释放改地址，XSHUT 不能用 35/36/39（仅输入），建议挪到 GPIO4/5 之外的普通脚并同步修改 `pin_config.h`。

## 已知限制

1. 编码器为 1 倍频计数（A 相上升沿），分辨率 2970 计数/转。需要更高精度时改 PCNT 硬件正交解码，可到 4 倍频 11880。
2. 遥测帧里没有电流值——TB6612 无电流采样。加 INA219（I2C，0x40）后可在 `sensors.cpp` 补一个字段。
3. 速度环默认按"额定转速 28rpm"给前馈，实际前馈系数需用台架数据标定（固定 PWM 测稳态转速，取斜率）。
4. 位置环未实现，背隙 1–2° 会吃掉精度；要定位请加 IMU 或视觉外环。

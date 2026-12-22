# 固件代码逐层讲解

> 配套工程：`D:\magbot\firmware`　　适用：赛道B 磁吸底盘 W2 阶段

---

## 0. 先看整体：一次"前进"命令走完的全程

理解代码最快的办法，是跟着一条指令走一遍。假设你在手机 App 上把摇杆推到正前方：

| 时刻 | 发生什么 | 在哪个文件 |
|---|---|---|
| t=0ms | App 组装 6 字节帧 `A5 01 01 50 00 3C`，写入控制特征 | 手机端 |
| t≈15ms | ESP32 收到 GATT 写事件，回调 `onWrite` 被触发 | `ble_link.cpp` |
| t+0ms | 校验长度、帧头、CRC；通过后把油门/转向存进 `s_cmd` | `ble_link.cpp` |
| t+10ms | 主循环 tick 到点：读指令 → 判故障 → 调用 `drive.update()` | `main.cpp` |
| t+10ms | 摇杆混合算出左右轮目标转速 | `drive.cpp` |
| t+10ms | 斜坡限制加速度 → PI 算占空比 → 写 IN1/IN2/PWM | `drive.cpp` |
| t+10ms | TB6612 输出，电机转起来 | 硬件 |
| 每 10ms | 编码器中断累加计数，换算出 rpm，反馈进 PI | `drive.cpp` |
| t+50ms | 组 14 字节遥测帧，notify 回手机 | `main.cpp` |

**关键认知：控制周期是 10ms（100Hz），通信周期是 50ms（20Hz），两者不同频。** 手机发得慢不要紧，车上每 10ms 都在用自己的最新指令算一次。

---

## 1. `protocol.h` —— 帧格式与校验

这个文件不含任何逻辑，只有"数据长什么样"和"怎么判断数据没坏"。

### 1.1 为什么用 `__attribute__((packed))`

```cpp
struct __attribute__((packed)) CtrlFrame {
    uint8_t head;
    uint8_t seq;
    uint8_t mode;
    int8_t  throttle;
    int8_t  steer;
    uint8_t crc;
};
```

编译器默认会做**内存对齐**——为了让 CPU 访问更快，可能在字段之间插入空白字节。如果不加 `packed`，这个结构体可能变成 8 字节而不是 6 字节，手机端按 6 字节发过来就会错位。

### 1.2 `static_assert` 是保险丝

```cpp
static_assert(sizeof(CtrlFrame) == 6, "CtrlFrame 必须为 6 字节");
```

这行在**编译期**检查。如果哪天有人加了个字段忘了改协议，编译直接失败，不会等到烧进板子才发现收发对不上。

### 1.3 CRC8 为什么这么写

```cpp
uint8_t c = 0x00;
while (len--) {
    c ^= *data++;
    for (uint8_t i = 0; i < 8; i++) {
        c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
}
```

逐位运算：每处理一个字节，先异或进寄存器，然后循环 8 次，每次左移一位；如果移出去的那位是 1，就和多项式 `0x07` 异或。

多项式 `0x07` 是 CRC-8/ATM，工业上最常见的一种。手机端必须用**完全相同的多项式、初值、是否取反**，否则永远校验不过。文档里给了 Kotlin 版参考实现。

### 1.4 三重校验

```cpp
if (n != sizeof(CtrlFrame)) return false;   // 长度对不对
if (f->head != HEAD_CTRL)   return false;   // 帧头对不对
if (f->mode > MODE_ESTOP)   return false;   // 字段范围对不对
return crc8(p, n - 1) == f->crc;            // 数据有没有被改
```

四道关，任何一道不过就整帧丢弃。**宁可丢一帧，也不执行一个坏指令**——这是运动控制的基本纪律。

---

## 2. `pin_config.h` —— 引脚与常量

### 2.1 选脚的三条硬规则

```cpp
// 1. 避开 strapping 脚 0 / 2 / 12 / 15
// 2. 编码器用普通 GPIO（带内部上拉）
// 3. ADC 用 ADC1 通道
```

- **strapping 脚**：ESP32 上电瞬间会读这几个脚的电平来决定启动模式。如果你把电机方向脚接在 GPIO12 上，而它上电时恰好被拉低，板子就进不了正常启动。
- **GPIO34–39 是"仅输入"**：没有输出驱动能力，也没有内部上拉。所以电池检测放这里合适（只读模拟量），编码器不能放（需要上拉）。
- **ADC2 在 WiFi/BLE 开启时不可用**：这是 ESP32 的硬件限制，所以模拟量必须走 ADC1（32–39）。

### 2.2 机械常量集中在一处

```cpp
#define ENC_PPR          11.0f
#define GEAR_RATIO       270.0f
#define ENC_CPR_SINGLE   (ENC_PPR * GEAR_RATIO)   // 2970
#define WHEEL_DIA_M      0.062f
```

改轮径、换减速比，只改这几行，全工程自动跟着变。这是"参数不散落"的基本功，也是答辩时能说清"改型只改一处"的底气。

---

## 3. `drive.cpp` —— 最核心的一层

### 3.1 PWM 初始化的版本分支

```cpp
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(p.pin, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(p.ch, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(p.pin, p.ch);
#endif
```

Arduino-ESP32 在 3.x 大改了 LEDC 的 API：

| 版本 | 绑定方式 | 写占空比 |
|---|---|---|
| 2.x | 先 `ledcSetup(通道,...)`，再 `ledcAttachPin(引脚, 通道)` | `ledcWrite(通道, 值)` |
| 3.x | 一句 `ledcAttach(引脚, 频率, 位数)` | `ledcWrite(引脚, 值)` |

2.x 里"通道"是你自己分配的编号，3.x 直接用引脚号当通道。这段 `#if` 让同一份代码在两个版本下都能编过——否则换台电脑就报错。

### 3.2 20kHz / 10bit 是怎么定的

```cpp
static const int PWM_FREQ_HZ  = 20000;
static const int PWM_RES_BITS = 10;      // 1024 级
```

- **20kHz**：高于人耳听觉上限，电机不会啸叫；同时远高于控制带宽（5Hz），不会干扰调节。
- **10bit**：8bit 只有 256 级，低速时一个台阶就是 0.4% 占空比，会明显"跳"。10bit 有 1024 级，低速更细腻——这对你们这种"死区大、要在低速段精细控制"的减速电机很重要。

### 3.3 编码器为什么这样接

```cpp
static void IRAM_ATTR isrEncL() {
    s_cntL += (digitalRead(PIN_ENC_LB) ? 1 : -1);
    s_encAlive = true;
}
attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
```

三个要点：

1. **只在 A 相上升沿触发**（1 倍频）。A 相每转 2970 个脉冲，37rpm 时约 1.8kHz，两个电机合计 3.7kHz——中断负担很轻。
2. **进中断后立刻读 B 相**：A 上升沿时如果 B 是高电平，说明正转；是低电平，反转。这就是增量式编码器判方向的原理。
3. **`IRAM_ATTR` 必须加**：它把这个函数放进内部 RAM。如果放在 Flash 里，而 Flash 正在被写（比如 OTA 或读文件），中断会崩。

> 想要 4 倍频（11880 计数/转）可以改用 PCNT 硬件单元，但代码复杂度上一个台阶。**W2 阶段用 1 倍频完全够**，先把功能跑通。

### 3.4 5 点滑动平均

```cpp
s_ringL[s_ringIdx] = rL;
s_ringIdx = (s_ringIdx + 1) % 5;
rpmL_ = ringAvg(s_ringL);
```

10ms 窗口下，28rpm 只有约 13.9 个计数。单个计数的误差就是 7%，测速会剧烈抖动，PI 跟着抖。

取 5 个周期的平均（相当于 50ms 窗口，约 69 个计数），量化误差降到 1.4%。**代价是响应变慢 50ms**——对转速环来说这个延迟可以接受，对位置环就不行了。

### 3.5 摇杆混合：为什么手机只发两个数

```cpp
float lN = t + s;      // 右转时左轮加速
float rN = t - s;
float m = fmaxf(1.0f, fmaxf(fabsf(lN), fabsf(rN)));
lN /= m;               // 归一化
rN /= m;
```

这叫 **arcade drive（摇杆混合）**：

| 动作 | throttle | steer | 左轮 | 右轮 |
|---|---|---|---|---|
| 前进 | +100 | 0 | +100 | +100 |
| 原地右转 | 0 | +100 | +100 | −100 |
| 边走边右转 | +80 | +30 | +110→100 | +50 |

最后那个归一化很关键：当 `|t|+|s| > 1` 时（比如油门拉满还打方向），直接相加减会超出 100%，归一化把两者按比例压回去，**保持转向意图不变但总输出不超限**。

这样做的好处是：手机端不需要知道轮距、减速比、轮径。**换底盘不用改 App**。

### 3.6 斜坡：为什么不能直接给目标值

```cpp
float step = tuning_.accRpmPerSec * dt;
if (tgt > ref)      ref = fminf(ref + step, tgt);
else if (tgt < ref) ref = fmaxf(ref - step, tgt);
```

每 10ms 最多变化 `acc * 0.01 = 0.28rpm`。从 0 到 28rpm 需要 1 秒。

直接给目标值会发生什么：占空比瞬间从 0 跳到 60%，电流冲击大，轮子打滑，磁板可能被"甩"得滑移。斜坡把这个冲击摊平。

### 3.7 PI 的三个细节

```cpp
float dir = (ref >= 0) ? 1.0f : -1.0f;
float err = refAbs - meas * dir;      // 统一到"指令方向"再算误差

ig += tuning_.ki * err * dt;
ig = constrain(ig, 0.0f, tuning_.pwmCapPct);   // 单向积分 + 上限

float ff = tuning_.kickPwmPct + (refAbs / tuning_.maxRpm) * (tuning_.pwmCapPct - tuning_.kickPwmPct);
float u  = ff + tuning_.kp * err + ig;
```

**① 为什么把误差统一到指令方向**：如果目标 −20rpm、实测 +5rpm，直接相减误差是 −25，符号混乱。取绝对值后，正转和反转用同一套公式，只需在最后乘 `dir`。

**② 为什么积分只能加不能减**：直流电机只能输出正向力矩（反向靠换向），所以积分项代表"需要额外补多少占空比"，物理上不可能为负。钳在上限是**抗饱和**——否则堵转时积分会一路涨到几千，等负载卸掉后要很久才退回来，表现为"松手后还在冲"。

**③ 为什么要前馈 ff**：PI 是"先看到误差才动作"，天生滞后。前馈直接按转速给一个基础占空比，PI 只负责修剩下的偏差。有了它，PI 可以调得很软，不容易振荡。

### 3.8 起转台阶：绕开死区

```cpp
if (fabsf(meas) < 0.5f) u = fmaxf(u, tuning_.kickPwmPct);
```

减速电机的静摩擦很大，占空比低于 18% 根本不转。如果目标转速很小时 PI 只给 10%，电机会**一动不动地耗着 0.65A 电流发热**，积分还会一路涨。

这行代码的意思是：**只要还没转起来，至少给到 18%**。转起来之后 PI 自然接管。

### 3.9 堵转判断

```cpp
bool commanded = (fabsf(refL_) > 5.0f) || (fabsf(refR_) > 5.0f);
bool notMoving = (fabsf(rpmL_) < STALL_RPM_EPS) && (fabsf(rpmR_) < STALL_RPM_EPS);
if (commanded && notMoving) {
    stallMs_ += dt*1000;
    if (stallMs_ > 1000) { stall_ = true; stop(); }
}
```

"给了指令但轮子不转"——这就是堵转。持续 1 秒就停机。

**为什么是 1 秒而不是 100ms**：起步瞬间轮子还没转起来，判太急会误触发。1 秒是个折中：既能在电机发热前切断，又不会打断正常起步。

---

## 4. `ble_link.cpp` —— 通信层

### 4.1 GATT 三个特征的分工

```cpp
ctrl  = createCharacteristic(UUID_CTRL, PROPERTY_WRITE | PROPERTY_WRITE_NR);
s_tele= createCharacteristic(UUID_TELE, PROPERTY_NOTIFY | PROPERTY_READ);
cfg   = createCharacteristic(UUID_CFG,  PROPERTY_WRITE | PROPERTY_WRITE_NR);
```

| 特征 | 方向 | 为什么这么设 |
|---|---|---|
| 控制 | 手机写 | 用 `WRITE_NR`（无应答），延迟比带应答低一半，丢一帧下一帧自然覆盖 |
| 遥测 | 车通知 | `NOTIFY` 不需要手机主动读，20Hz 推送很省电 |
| 配置 | 手机写 | 独立通道，改参数不占用控制带宽 |

### 4.2 断连回调为什么必须清指令

```cpp
void onDisconnect(BLEServer* server) override {
    s_connected = false;
    s_cmd.throttle = 0;
    s_cmd.steer = 0;
    s_cmd.mode = MODE_STOP;
    server->startAdvertising();
}
```

如果不清，最后一次的"前进 80%"会一直留在内存里。手机走远了，车还以为你要前进——这是最危险的一类 bug。

清完之后再 `startAdvertising()`，让手机能重新连上。

### 4.3 为什么要 `BLE2902` 描述符

```cpp
s_tele->addDescriptor(new BLE2902());
```

BLE 的规范要求：客户端（手机）必须先往一个叫 CCCD（UUID `2902`）的描述符里写 `01 00`，服务端才会开始发通知。

**不加这个描述符，手机端 `notify` 永远收不到数据**——这是新手最常踩的坑，症状是"连上了但没反应"。

### 4.4 序号统计丢帧

```cpp
if ((uint8_t)(s_cmd.seq + 1) != f->seq) s_cmd.lostCnt++;
```

正常情况序号是 0,1,2,3… 逐个递增。如果收到 0 之后直接来了 3，说明中间丢了 2 帧。这里只做统计不拒绝——**丢一帧不该让车停下来**（后面还有 500ms 超时兜底）。

---

## 5. `main.cpp` —— 安全链与调度

### 5.1 初始化顺序

```cpp
drive.begin();        // 先把电机置于安全状态
sensors.begin();
ble.begin(name, onConfigFrame);
```

**先关电机，再开通信。** 反过来的话，蓝牙先就绪、手机连上发指令，而此时驱动引脚还没初始化，可能出现一瞬间的乱动作。

### 5.2 安全链的优先级

```cpp
bool fault = s_estop || lowBat || linkFault || stall;
if (fault) {
    drive.stop();          // 硬停：直接切断
} else if (mode == MODE_RUN && (thr || steer)) {
    drive.update(dt, thr, steer);
} else {
    drive.update(dt, 0, 0); // 软停：走斜坡减速
}
```

注意这里区分了**硬停**和**软停**：

| 类型 | 触发条件 | 行为 | 理由 |
|---|---|---|---|
| 硬停 | 急停 / 欠压 / 超时 / 堵转 | `stop()` 立即断桥 | 故障状态不能犹豫 |
| 软停 | 主动松手（mode=STOP） | `update(dt,0,0)` 斜坡降速 | 墙面上硬停会让车"点头"，磁板可能滑移 |

这个区分是有意的：**故障要快，操作要柔。**

### 5.3 急停为什么是锁存的

```cpp
if (mode == MODE_ESTOP) {
    s_estop = true;
} else if (mode == MODE_STOP) {
    s_estop = false;
}
```

按下急停后，即使手机接着发 `mode=1`（行驶），`s_estop` 仍然是 true，车不动。必须显式发 `mode=0` 才解除。

**防止误触后摇杆一动车就窜出去。**

### 5.4 20Hz 遥测的标志位

```cpp
if (drive.rpmL() != 0.0f || drive.rpmR() != 0.0f)  f.flags |= (1u << FLAG_RUNNING);
if (vbat < VBAT_MIN_V)                            f.flags |= (1u << FLAG_LOWBAT);
...
```

用**位图**而不是字符串发状态，14 个字节就能带上转速、电压、三路距离和 9 个状态位。手机端只需 `(flags >> 1) & 1` 就能取出"是否低压"。

---

## 6. 常见改动指引

| 想改什么 | 改哪里 | 注意 |
|---|---|---|
| 轮径 62 → 75mm | `pin_config.h` 的 `WHEEL_DIA_M` | 里程和速度换算自动跟着变 |
| 换减速比 | `GEAR_RATIO` | 同时要改 `MOTOR_RATED_RPM` |
| 电机转向反了 | `drive.cpp` 的 `DIR_SIGN` | 左右镜像安装，右轮默认 `-1` |
| 加速太猛/太肉 | `DriveTuning.accRpmPerSec` | 也可用配置帧 `A6` 在线改 |
| 低速抖 | 加大 `ki`，或把滑动平均窗口从 5 改到 8 | 代价是响应变慢 |
| 想跑更快 | `pwmCapPct` 从 60 提到 80 | **先确认堵转电流没超 TB6612 的 1.2A** |
| 加第三路传感器 | `sensors.cpp` 的 `update()` | 遥测帧的 distF/L/R 已经留好位置 |

---

## 7. 三个答辩可能会问的问题

**Q：为什么不用经典蓝牙串口（SPP）？**
A：iOS 不支持 SPP，微信小程序也不支持；BLE 是唯一三端通用的方案。代价是要写 GATT 客户端，但帧长控制在 20 字节内就不需要协商 MTU。

**Q：为什么遥测帧里没有电流？**
A：TB6612 没有电流采样引脚。现在的堵转保护靠"有指令但编码器不转"间接判断，响应约 1 秒。加 INA219（¥10，I2C）后可以做到 10ms 级限流，帧里加 2 字节即可。

**Q：为什么位置环没做？**
A：270 档减速箱背隙 1–2°，折算到 62mm 轮面是 ±1mm，位置环精度被背隙锁死。而且编码器测的是轮子转角不是车身位移，打滑时位置环会"自欺欺人"。当前阶段做速度环是性价比最高的选择。

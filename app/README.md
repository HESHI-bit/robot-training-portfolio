# MagBot 手机端（React Native + react-native-ble-plx）

> 对应固件：`D:\magbot\firmware`　协议 v1 / 固件 0.2
> 路径必须在**纯英文目录**下（Gradle 遇到中文路径会报错，和 ESP32 的 map 文件问题是同一个原因）

---

## 一、先初始化原生工程

我们这份只包含 `src/`、`App.tsx`、`__tests__/`，**不含 android/ 和 ios/ 原生工程**（那两个目录由脚手架生成，手写不可靠）。

```bash
cd D:\magbot
npx @react-native-community/cli@latest init MagBotApp
```

需要 Node 18+。初始化完之后，把本目录的文件拷进去：

```bash
# 假设你在 D:\magbot 下
xcopy app\src        MagBotApp\src /E /I
copy  app\App.tsx    MagBotApp\App.tsx
xcopy app\__tests__  MagBotApp\__tests__ /E /I
```

然后装蓝牙库：

```bash
cd D:\magbot\MagBotApp
npm install react-native-ble-plx
```

> **不要用 Expo**。`react-native-ble-plx` 是原生模块，Expo Go 跑不了，必须 development build 或裸 RN。

---

## 二、原生权限配置（漏了必然扫不到设备）

### Android：`android/app/src/main/AndroidManifest.xml`

在 `<application>` **之前**加：

```xml
<uses-permission android:name="android.permission.BLUETOOTH_SCAN"
                 android:usesPermissionFlags="neverForLocation" />
<uses-permission android:name="android.permission.BLUETOOTH_CONNECT" />
<uses-permission android:name="android.permission.ACCESS_FINE_LOCATION"
                 android:maxSdkVersion="30" />
```

三行的分工：

- Android 12+ 要 `BLUETOOTH_SCAN` / `BLUETOOTH_CONNECT`（运行时申请，代码里已处理）
- Android 11 及以下扫描蓝牙**必须有定位权限**，所以保留 `ACCESS_FINE_LOCATION` 并限 `maxSdkVersion="30"`
- `neverForLocation` 声明"不用蓝牙推断位置"，能免掉部分机型的额外弹窗

### iOS：`ios/MagBotApp/Info.plist`

```xml
<key>NSBluetoothAlwaysUsageDescription</key>
<string>连接磁吸爬壁车进行遥控</string>
<key>NSBluetoothPeripheralUsageDescription</key>
<string>连接磁吸爬壁车进行遥控</string>
```

改完执行：

```bash
cd ios && pod install && cd ..
```

---

## 三、运行

```bash
# 终端 1：Metro
npx react-native start

# 终端 2：装到真机
npx react-native run-android
# 或
npx react-native run-ios
```

**必须用真机。** 模拟器没有蓝牙硬件，`startDeviceScan` 会一直不回调。

---

## 四、代码结构

| 文件 | 职责 | 是否依赖 React |
|---|---|---|
| `src/protocol.ts` | 帧打包/解析、CRC8、base64、单位换算 | ❌ 纯函数，可单测 |
| `src/ble.ts` | 扫描、连接、20Hz 发送、通知订阅、权限 | ❌ 纯 TS 类 |
| `src/useRobot.ts` | 把 BLE 状态接进 React | ✅ |
| `src/Joystick.tsx` | 虚拟摇杆 | ✅ |
| `App.tsx` | 界面拼装 | ✅ |

分层的意义：**协议层和 BLE 层都能脱离界面单独测**。跑 `npm test` 会执行 `__tests__/protocol.test.ts` 里 9 个用例，其中 CRC 的期望值是用 Python 独立算出来的。

---

## 五、联调顺序（别跳）

| 步骤 | 动作 | 通过判据 |
|---|---|---|
| 1 | `npm test` | 9 个用例全绿 |
| 2 | 车通电，按"连接" | 状态变"已连接"，顶部显示固件号和轮径 |
| 3 | 看三个数字 | 电压约 11–12.6V，转速 0.0 |
| 4 | 手推摇杆向上一点点 | 两轮同向爬升，"运行"灯亮 |
| 5 | 松手 | 0.5 秒内降到 0，不停在中间 |
| 6 | 点"急停" | 立即停，且摇杆再推也不动 |
| 7 | 点"清故障"再推摇杆 | 恢复可控 |
| 8 | 关掉 App | 车 0.5 秒内自己停（通信超时） |

第 8 步是手册 7.3 要求的"通信超时停车"，一定要单独验一次。

---

## 六、常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 扫描一直是"搜索中" | 权限没给 / 车没在广播 | 检查系统设置里的"附近设备"权限；串口应打印 `advertising as MagBot-XXXX` |
| 扫到了但连不上 | 还在扫描 | 代码里已先 `stopDeviceScan` 再连；若自己改过，注意安卓不能边扫边连 |
| 连上不显示数据 | 通知没订阅 | `monitorCharacteristicForService` 会自动开 notify，别手动删掉 |
| 摇杆推了车不动 | CRC 不一致 | 先跑 `npm test`，绿了才说明协议对 |
| 车一直跑不停 | 松手没发停车帧 | `release()` 里先写一帧 STOP 再清输入 |
| iOS 连不上 | 没加 Info.plist 键 | 补上后 `pod install` 重新编译 |
| 安卓 11 扫不到 | 系统定位服务没开 | 打开手机"位置信息"开关（不是权限，是总开关） |

---

## 七、为什么不用 Expo

`react-native-ble-plx` 需要访问原生蓝牙 API，Expo Go 的沙箱里没有这个模块。用 Expo 的话必须 `expo prebuild` + development build，等于绕一圈回到裸 RN。**直接裸 RN 省事。**

---

## 八、界面之外还能做什么

现在这版是最小可用：摇杆 + 三个数字 + 五个状态灯 + 四个按钮。后续可以加：

- 遥测曲线（转速随时间，用 `react-native-svg` 画）
- 参数面板（读写 A103，把 Kp/Ki 做成滑块）
- 里程显示（A105 清零）
- 距离条（遥测里的 distF/L/R，接上 ToF 后就有值）
- 手势：双击急停、长按加速

这些都不需要改协议，只是读更多字段。

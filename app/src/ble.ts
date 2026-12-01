/**
 * BLE 连接层：扫描、连接、20Hz 发送、通知订阅、断线处理
 *
 * 只依赖 react-native-ble-plx 和 protocol.ts，不含任何 UI 逻辑。
 */
import { BleManager, Device, Subscription } from 'react-native-ble-plx';
import { PermissionsAndroid, Platform } from 'react-native';
import {
  UUID,
  MODE_STOP,
  MODE_ESTOP,
  buildCtrl,
  buildCmd,
  parseTelemetry,
  parseInfo,
  toBase64,
  fromBase64,
  Telemetry,
  Info,
} from './protocol';

export type LinkStatus = 'idle' | 'scanning' | 'connecting' | 'connected' | 'error';

export interface DriveInput {
  mode: number;
  throttle: number; // -100..100
  steer: number;    // -100..100
}

const CONTROL_PERIOD_MS = 50; // 20Hz，与固件设计一致

/* ------------------------------------------------------------------ */
/* Android 12+ 必须动态申请蓝牙权限，否则扫描直接返回空列表             */
/* ------------------------------------------------------------------ */
export async function ensureBlePermissions(): Promise<boolean> {
  if (Platform.OS !== 'android') return true;

  const api = Number(Platform.Version);
  if (api >= 31) {
    const res = await PermissionsAndroid.requestMultiple([
      'android.permission.BLUETOOTH_SCAN' as never,
      'android.permission.BLUETOOTH_CONNECT' as never,
    ]);
    return Object.values(res).every(v => v === PermissionsAndroid.RESULTS.GRANTED);
  }

  const res = await PermissionsAndroid.request(
    'android.permission.ACCESS_FINE_LOCATION' as never,
  );
  return res === PermissionsAndroid.RESULTS.GRANTED;
}

/* ------------------------------------------------------------------ */
export class RobotLink {
  private manager = new BleManager();
  private device: Device | null = null;
  private teleSub: Subscription | null = null;
  private discSub: Subscription | null = null;
  private loop: ReturnType<typeof setInterval> | null = null;

  private seq = 0;
  private input: DriveInput = { mode: MODE_STOP, throttle: 0, steer: 0 };
  private destroyed = false;

  onTelemetry?: (t: Telemetry) => void;
  onInfo?: (i: Info) => void;
  onStatus?: (s: LinkStatus, msg?: string) => void;

  /* ---------------- 连接 ---------------- */
  async connect(timeoutMs = 12000): Promise<void> {
    const ok = await ensureBlePermissions();
    if (!ok) {
      this.onStatus?.('error', '蓝牙权限被拒绝');
      throw new Error('permission denied');
    }

    await this.waitPoweredOn();
    this.onStatus?.('scanning');

    return new Promise<void>((resolve, reject) => {
      let settled = false;
      let timer: ReturnType<typeof setTimeout>;

      const finish = (err?: Error) => {
        if (settled) return;
        settled = true;
        clearTimeout(timer);
        this.manager.stopDeviceScan();
        if (err) {
          this.onStatus?.('error', err.message);
          reject(err);
        } else {
          resolve();
        }
      };

      timer = setTimeout(
        () => finish(new Error('扫描超时：确认小车已上电并在广播')),
        timeoutMs,
      );

      this.manager.startDeviceScan(
        [UUID.svc],
        { allowDuplicates: false },
        (error, device) => {
          if (error) {
            finish(new Error(error.message));
            return;
          }
          if (!device?.name?.startsWith('MagBot-')) return;

          // 找到目标，先停扫描再连（安卓同时扫描+连接会失败）
          this.manager.stopDeviceScan();
          this.attach(device).then(() => finish()).catch(e => finish(e as Error));
        },
      );
    });
  }

  private waitPoweredOn(timeoutMs = 6000): Promise<void> {
    return new Promise((resolve, reject) => {
      let settled = false;
      let sub: Subscription;
      let timer: ReturnType<typeof setTimeout>;

      const done = (err?: Error) => {
        if (settled) return;
        settled = true;
        clearTimeout(timer);
        sub?.remove();
        err ? reject(err) : resolve();
      };

      timer = setTimeout(() => done(new Error('蓝牙未开启')), timeoutMs);
      sub = this.manager.onStateChange(state => {
        if (state === 'PoweredOn') done();
      }, true);
    });
  }

  private async attach(dev: Device): Promise<void> {
    this.onStatus?.('connecting', dev.name ?? '');

    const d = await dev.connect();
    await d.discoverAllServicesAndCharacteristics();
    this.device = d;

    this.discSub = d.onDisconnected(() => this.handleDisconnect());

    // 读设备信息（只读一次，用来把 rpm 换算成 cm/s）
    try {
      const ch = await d.readCharacteristicForService(UUID.svc, UUID.info);
      const info = ch.value ? parseInfo(fromBase64(ch.value)) : null;
      if (info) this.onInfo?.(info);
    } catch {
      // 读失败不阻塞连接，后面仍可正常控制
    }

    // 订阅遥测
    this.teleSub = d.monitorCharacteristicForService(UUID.svc, UUID.tele, (err, ch) => {
      if (err || !ch?.value) return;
      const t = parseTelemetry(fromBase64(ch.value));
      if (t) this.onTelemetry?.(t);
    });

    this.startLoop();
    this.onStatus?.('connected', d.name ?? '');
  }

  /* ---------------- 控制 ---------------- */
  setInput(patch: Partial<DriveInput>) {
    this.input = { ...this.input, ...patch };
  }

  getInput(): DriveInput {
    return this.input;
  }

  private startLoop() {
    this.stopLoop();
    this.loop = setInterval(() => {
      const d = this.device;
      if (!d) return;
      const frame = buildCtrl(this.seq++, this.input.mode, this.input.throttle, this.input.steer);
      d.writeCharacteristicWithoutResponseForService(UUID.svc, UUID.ctrl, toBase64(frame))
        .catch(() => {}); // 丢一帧无所谓，下一帧覆盖
    }, CONTROL_PERIOD_MS);
  }

  private stopLoop() {
    if (this.loop) {
      clearInterval(this.loop);
      this.loop = null;
    }
  }

  /** 松手：先发停车帧，再清零输入（不要直接 stopLoop，会漏掉最后一帧） */
  async release() {
    this.input = { mode: MODE_STOP, throttle: 0, steer: 0 };
    await this.writeOnce();
  }

  /** 急停：锁存，必须用 release() 才能解除 */
  async estop() {
    this.input = { mode: MODE_ESTOP, throttle: 0, steer: 0 };
    await this.writeOnce();
  }

  private async writeOnce() {
    const d = this.device;
    if (!d) return;
    const frame = buildCtrl(this.seq++, this.input.mode, this.input.throttle, this.input.steer);
    try {
      await d.writeCharacteristicWithoutResponseForService(UUID.svc, UUID.ctrl, toBase64(frame));
    } catch {}
  }

  async sendCommand(cmd: number) {
    const d = this.device;
    if (!d) return;
    try {
      await d.writeCharacteristicWithoutResponseForService(
        UUID.svc, UUID.cmd, toBase64(buildCmd(cmd)),
      );
    } catch {}
  }

  /* ---------------- 断开 ---------------- */
  private handleDisconnect() {
    this.stopLoop();
    this.teleSub?.remove();
    this.teleSub = null;
    this.device = null;
    this.input = { mode: MODE_STOP, throttle: 0, steer: 0 };
    if (!this.destroyed) this.onStatus?.('idle', '连接已断开');
  }

  async disconnect() {
    this.stopLoop();
    await this.writeOnce(); // 尽力发一帧停车
    this.teleSub?.remove();
    this.discSub?.remove();
    this.teleSub = null;
    this.discSub = null;
    try {
      await this.device?.cancelConnection();
    } catch {}
    this.device = null;
    this.onStatus?.('idle');
  }

  destroy() {
    this.destroyed = true;
    this.stopLoop();
    this.teleSub?.remove();
    this.discSub?.remove();
    this.manager.destroy();
  }
}

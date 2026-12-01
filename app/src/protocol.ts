/**
 * 协议层：与固件 include/protocol.h 一一对应
 *
 * 这个文件是纯函数，不依赖 React / BLE，可以在 Jest 里单独测。
 * 改协议时必须同步改 protocol.h 和这里的帧长常量。
 */

export const UUID = {
  svc:  '0000a100-0000-1000-8000-00805f9b34fb',
  ctrl: '0000a101-0000-1000-8000-00805f9b34fb',
  tele: '0000a102-0000-1000-8000-00805f9b34fb',
  cfg:  '0000a103-0000-1000-8000-00805f9b34fb',
  info: '0000a104-0000-1000-8000-00805f9b34fb',
  cmd:  '0000a105-0000-1000-8000-00805f9b34fb',
};

export const HEAD_CTRL = 0xa5;
export const HEAD_TELEM = 0x5a;
export const HEAD_CONFIG = 0xa6;
export const HEAD_INFO = 0xa7;
export const HEAD_CMD = 0xa8;

export const MODE_STOP = 0;
export const MODE_RUN = 1;
export const MODE_ESTOP = 2;

export const CMD_CLEAR_ODOM = 1;
export const CMD_RESET_CONFIG = 2;
export const CMD_SELF_TEST = 3;
export const CMD_CLEAR_FAULT = 4;

/* ------------------------------------------------------------------ */
/* CRC8 —— 多项式 0x07，初值 0，不取反、不异或输出                      */
/* 必须与固件 crc8() 完全一致，否则每一帧都会被丢弃                     */
/* ------------------------------------------------------------------ */
export function crc8(bytes: Uint8Array, len: number): number {
  let c = 0;
  for (let i = 0; i < len; i++) {
    c ^= bytes[i];
    for (let b = 0; b < 8; b++) {
      c = c & 0x80 ? ((c << 1) ^ 0x07) & 0xff : (c << 1) & 0xff;
    }
  }
  return c;
}

/* ------------------------------------------------------------------ */
/* 控制帧：6 字节                                                      */
/* ------------------------------------------------------------------ */
export function buildCtrl(
  seq: number,
  mode: number,
  throttle: number,
  steer: number,
): Uint8Array {
  const b = new Uint8Array(6);
  b[0] = HEAD_CTRL;
  b[1] = seq & 0xff;
  b[2] = mode & 0xff;
  b[3] = throttle & 0xff; // 负数靠 & 0xff 转补码
  b[4] = steer & 0xff;
  b[5] = crc8(b, 5);
  return b;
}

/* ------------------------------------------------------------------ */
/* 命令帧：3 字节                                                      */
/* ------------------------------------------------------------------ */
export function buildCmd(cmd: number): Uint8Array {
  const b = new Uint8Array(3);
  b[0] = HEAD_CMD;
  b[1] = cmd & 0xff;
  b[2] = crc8(b, 2);
  return b;
}

/* ------------------------------------------------------------------ */
/* 配置帧：7 字节                                                      */
/* ------------------------------------------------------------------ */
export interface Config {
  maxRpm: number;
  accRpm: number;
  pwmCap: number;
  kp: number;
  ki: number;
}

export function buildConfig(c: Config): Uint8Array {
  const b = new Uint8Array(7);
  b[0] = HEAD_CONFIG;
  b[1] = Math.round(c.maxRpm) & 0xff;
  b[2] = Math.round(c.accRpm) & 0xff;
  b[3] = Math.round(c.pwmCap) & 0xff;
  b[4] = Math.round(c.kp * 10) & 0xff;
  b[5] = Math.round(c.ki * 10) & 0xff;
  b[6] = crc8(b, 6);
  return b;
}

export function parseConfig(b: Uint8Array): Config | null {
  if (b.length !== 7 || b[0] !== HEAD_CONFIG) return null;
  if (crc8(b, 6) !== b[6]) return null;
  return {
    maxRpm: b[1],
    accRpm: b[2],
    pwmCap: b[3],
    kp: b[4] / 10,
    ki: b[5] / 10,
  };
}

/* ------------------------------------------------------------------ */
/* 遥测帧：14 字节                                                     */
/* ------------------------------------------------------------------ */
export interface Telemetry {
  seq: number;
  flags: number;
  running: boolean;
  lowbat: boolean;
  stall: boolean;
  linkLost: boolean;
  estop: boolean;
  encOk: boolean;
  rpmL: number;
  rpmR: number;
  vbat: number;
  distF: number; // 255 = 无效
  distL: number;
  distR: number;
}

export function parseTelemetry(b: Uint8Array): Telemetry | null {
  if (b.length !== 14 || b[0] !== HEAD_TELEM) return null;
  if (crc8(b, 13) !== b[13]) return null;

  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
  const flags = dv.getUint16(2, true); // true = 小端，ESP32 是小端

  return {
    seq: b[1],
    flags,
    running: !!(flags & (1 << 0)),
    lowbat: !!(flags & (1 << 1)),
    stall: !!(flags & (1 << 2)),
    linkLost: !!(flags & (1 << 3)),
    estop: !!(flags & (1 << 4)),
    encOk: !!(flags & (1 << 8)),
    rpmL: dv.getInt16(4, true) / 10,
    rpmR: dv.getInt16(6, true) / 10,
    vbat: dv.getUint16(8, true) / 1000,
    distF: b[10],
    distL: b[11],
    distR: b[12],
  };
}

/* ------------------------------------------------------------------ */
/* 设备信息帧：14 字节                                                 */
/* ------------------------------------------------------------------ */
export interface Info {
  protoVer: number;
  fw: string;
  wheelDia: number; // mm
  encPpr: number;
  gearRatio: number;
  cpr: number;
  maxRpm: number;
  pwmCap: number;
  sensors: number;
  tof: boolean;
  cam: boolean;
  imu: boolean;
}

export function parseInfo(b: Uint8Array): Info | null {
  if (b.length !== 14 || b[0] !== HEAD_INFO) return null;
  if (crc8(b, 13) !== b[13]) return null;

  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
  const sensors = b[12];

  return {
    protoVer: b[1],
    fw: `${b[2]}.${b[3]}`,
    wheelDia: b[4],
    encPpr: b[5],
    gearRatio: dv.getUint16(6, true),
    cpr: dv.getUint16(8, true),
    maxRpm: b[10],
    pwmCap: b[11],
    sensors,
    tof: !!(sensors & (1 << 0)),
    cam: !!(sensors & (1 << 1)),
    imu: !!(sensors & (1 << 2)),
  };
}

/* ------------------------------------------------------------------ */
/* 单位换算：rpm -> cm/s（用设备上报的轮径，不硬编码）                  */
/* ------------------------------------------------------------------ */
export function rpmToCmS(rpm: number, wheelDiaMm: number): number {
  return (rpm * Math.PI * wheelDiaMm) / 60 / 10;
}

/* ------------------------------------------------------------------ */
/* base64（react-native-ble-plx 用 base64 传值，不引第三方库）          */
/* ------------------------------------------------------------------ */
const B64 = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';

export function toBase64(bytes: Uint8Array): string {
  let out = '';
  for (let i = 0; i < bytes.length; i += 3) {
    const b0 = bytes[i];
    const b1 = i + 1 < bytes.length ? bytes[i + 1] : 0;
    const b2 = i + 2 < bytes.length ? bytes[i + 2] : 0;

    out += B64[b0 >> 2];
    out += B64[((b0 & 0x03) << 4) | (b1 >> 4)];
    out += i + 1 < bytes.length ? B64[((b1 & 0x0f) << 2) | (b2 >> 6)] : '=';
    out += i + 2 < bytes.length ? B64[b2 & 0x3f] : '=';
  }
  return out;
}

export function fromBase64(s: string): Uint8Array {
  const clean = s.replace(/=+$/, '');
  const out = new Uint8Array(Math.floor((clean.length * 6) / 8));
  let buffer = 0;
  let bits = 0;
  let idx = 0;

  for (let i = 0; i < clean.length; i++) {
    const v = B64.indexOf(clean[i]);
    if (v < 0) continue;
    buffer = (buffer << 6) | v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out[idx++] = (buffer >> bits) & 0xff;
    }
  }
  return out;
}

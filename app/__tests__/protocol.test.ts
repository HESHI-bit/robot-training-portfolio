import {
  crc8,
  buildCtrl,
  buildCmd,
  parseTelemetry,
  parseInfo,
  toBase64,
  fromBase64,
  rpmToCmS,
  HEAD_CTRL,
  HEAD_CMD,
  MODE_RUN,
} from '../src/protocol';

/**
 * 这些期望值是用 Python 独立算出来的，和固件 crc8() 同源。
 * 任何一条挂了，都说明协议实现和固件不一致 —— 别急着连车。
 */
describe('协议层', () => {
  test('CRC8 测试向量', () => {
    expect(crc8(new Uint8Array([0xa5, 0x00, 0x01, 0x32, 0x00]), 5)).toBe(0xa6);
    expect(crc8(new Uint8Array([0xa5, 0x01, 0x00, 0x00, 0x00]), 5)).toBe(0x08);
    expect(crc8(new Uint8Array([0xa5, 0x02, 0x01, 0x00, 0x32]), 5)).toBe(0xc7);
    expect(crc8(new Uint8Array([0xa5, 0x03, 0x01, 0xe2, 0x00]), 5)).toBe(0x26);
    expect(crc8(new Uint8Array([0xa8, 0x01]), 2)).toBe(0xb7);
  });

  test('控制帧打包', () => {
    const f = buildCtrl(0, MODE_RUN, 50, 0);
    expect(f.length).toBe(6);
    expect(f[0]).toBe(HEAD_CTRL);
    expect(Array.from(f)).toEqual([0xa5, 0x00, 0x01, 0x32, 0x00, 0xa6]);
  });

  test('负数油门转补码', () => {
    const f = buildCtrl(3, MODE_RUN, -30, 0);
    expect(f[3]).toBe(0xe2); // -30 & 0xff
  });

  test('命令帧', () => {
    const f = buildCmd(1);
    expect(f.length).toBe(3);
    expect(f[0]).toBe(HEAD_CMD);
    expect(f[2]).toBe(0xb7);
  });

  test('base64 往返', () => {
    const src = new Uint8Array([0xa5, 0x00, 0x01, 0x32, 0x00, 0xa6]);
    const back = fromBase64(toBase64(src));
    expect(Array.from(back)).toEqual(Array.from(src));
  });

  test('遥测帧解析（小端）', () => {
    const b = new Uint8Array(14);
    b[0] = 0x5a;
    b[1] = 7;
    // flags = 0x0005：bit0 running + bit2 stall
    b[2] = 0x05;
    b[3] = 0x00;
    // rpmL = -123 -> x10 = -1230 = 0xFB32
    b[4] = 0x32;
    b[5] = 0xfb;
    // rpmR = 250 -> x10 = 2500 = 0x09C4
    b[6] = 0xc4;
    b[7] = 0x09;
    // vbat = 11800 mV = 0x2E18
    b[8] = 0x18;
    b[9] = 0x2e;
    b[10] = 30;
    b[11] = 255;
    b[12] = 255;
    b[13] = crc8(b, 13);

    const t = parseTelemetry(b);
    expect(t).not.toBeNull();
    expect(t!.seq).toBe(7);
    expect(t!.running).toBe(true);
    expect(t!.stall).toBe(true);
    expect(t!.lowbat).toBe(false);
    expect(t!.rpmL).toBeCloseTo(-123.0, 3);
    expect(t!.rpmR).toBeCloseTo(250.0, 3);
    expect(t!.vbat).toBeCloseTo(11.8, 3);
    expect(t!.distF).toBe(30);
  });

  test('坏 CRC 必须被丢弃', () => {
    const b = new Uint8Array(14);
    b[0] = 0x5a;
    b[13] = 0x00; // 故意错的 CRC
    expect(parseTelemetry(b)).toBeNull();
  });

  test('设备信息帧解析', () => {
    const b = new Uint8Array(14);
    b[0] = 0xa7;
    b[1] = 1;
    b[2] = 0;
    b[3] = 2;
    b[4] = 62;
    b[5] = 11;
    b[6] = 270 & 0xff;      // gearRatio 低字节
    b[7] = 270 >> 8;
    b[8] = 2970 & 0xff;     // cpr 低字节
    b[9] = 2970 >> 8;
    b[10] = 28;
    b[11] = 60;
    b[12] = 0b0000_0001;    // 只有 ToF
    b[13] = crc8(b, 13);

    const info = parseInfo(b);
    expect(info).not.toBeNull();
    expect(info!.fw).toBe('0.2');
    expect(info!.wheelDia).toBe(62);
    expect(info!.gearRatio).toBe(270);
    expect(info!.cpr).toBe(2970);
    expect(info!.tof).toBe(true);
    expect(info!.cam).toBe(false);
  });

  test('rpm 换算 cm/s', () => {
    // 28rpm、62mm 轮径 -> 约 9.09 cm/s
    expect(rpmToCmS(28, 62)).toBeCloseTo(9.09, 1);
  });
});

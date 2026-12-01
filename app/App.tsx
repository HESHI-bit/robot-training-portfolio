import React, { useCallback, useMemo } from 'react';
import {
  Pressable,
  SafeAreaView,
  ScrollView,
  StyleSheet,
  Text,
  View,
} from 'react-native';

import { useRobot } from './src/useRobot';
import Joystick from './src/Joystick';
import { rpmToCmS } from './src/protocol';

const STATUS_TEXT: Record<string, string> = {
  idle: '未连接',
  scanning: '搜索中…',
  connecting: '连接中…',
  connected: '已连接',
  error: '出错',
};

export default function App() {
  const { status, message, info, tele, connect, disconnect, drive, estop, clearOdom, clearFault } =
    useRobot();

  const connected = status === 'connected';
  const wheel = info?.wheelDia ?? 62; // 没读到信息时按 62mm 兜底

  const speedL = useMemo(() => (tele ? rpmToCmS(tele.rpmL, wheel) : 0), [tele, wheel]);
  const speedR = useMemo(() => (tele ? rpmToCmS(tele.rpmR, wheel) : 0), [tele, wheel]);

  const onRelease = useCallback(() => {
    drive(0, 0);
  }, [drive]);

  return (
    <SafeAreaView style={styles.root}>
      <ScrollView contentContainerStyle={styles.content}>
        {/* 顶部状态 */}
        <View style={styles.header}>
          <View>
            <Text style={styles.title}>磁吸爬壁车</Text>
            <Text style={styles.sub}>
              {info ? `固件 ${info.fw} · 轮径 ${info.wheelDia}mm · ${info.cpr} 脉冲/转` : '读取设备信息中…'}
            </Text>
          </View>
          <View style={[styles.chip, connected ? styles.chipOk : styles.chipIdle]}>
            <Text style={[styles.chipText, connected && styles.chipTextOk]}>
              {STATUS_TEXT[status] ?? status}
            </Text>
          </View>
        </View>

        {!!message && <Text style={styles.message}>{message}</Text>}

        {/* 三个数字 */}
        <View style={styles.metrics}>
          <Metric label="左轮" value={tele ? tele.rpmL.toFixed(1) : '--'} unit="rpm" sub={`${speedL.toFixed(1)} cm/s`} />
          <Metric label="右轮" value={tele ? tele.rpmR.toFixed(1) : '--'} unit="rpm" sub={`${speedR.toFixed(1)} cm/s`} />
          <Metric
            label="电池"
            value={tele ? tele.vbat.toFixed(2) : '--'}
            unit="V"
            sub={tele && tele.lowbat ? '低压' : '正常'}
            danger={!!tele?.lowbat}
          />
        </View>

        {/* 状态位 */}
        <View style={styles.flags}>
          <Flag on={!!tele?.running} text="运行" />
          <Flag on={!!tele?.encOk} text="编码器" />
          <Flag on={!!tele?.stall} text="堵转" danger />
          <Flag on={!!tele?.linkLost} text="通信超时" danger />
          <Flag on={!!tele?.estop} text="急停" danger />
        </View>

        {/* 摇杆 */}
        <View style={styles.pad}>
          <Joystick onChange={drive} onRelease={onRelease} />
          <Text style={styles.padHint}>向上前进 · 左右转向 · 松手停车</Text>
        </View>

        {/* 按钮 */}
        <View style={styles.row}>
          <Btn
            text={connected ? '断开' : '连接'}
            primary={!connected}
            onPress={connected ? disconnect : connect}
          />
          <Btn text="急停" danger onPress={estop} disabled={!connected} />
        </View>

        <View style={styles.row}>
          <Btn text="里程清零" onPress={clearOdom} disabled={!connected} />
          <Btn text="清故障" onPress={clearFault} disabled={!connected} />
        </View>

        <Text style={styles.footer}>
          协议 v{info?.protoVer ?? 1} · 遥测 {tele ? `seq ${tele.seq}` : '等待中'}
        </Text>
      </ScrollView>
    </SafeAreaView>
  );
}

/* ---------------- 小组件 ---------------- */

function Metric(props: {
  label: string;
  value: string;
  unit: string;
  sub?: string;
  danger?: boolean;
}) {
  return (
    <View style={styles.metric}>
      <Text style={styles.metricLabel}>{props.label}</Text>
      <View style={styles.metricValueRow}>
        <Text style={[styles.metricValue, props.danger && styles.dangerText]}>{props.value}</Text>
        <Text style={styles.metricUnit}>{props.unit}</Text>
      </View>
      {!!props.sub && <Text style={styles.metricSub}>{props.sub}</Text>}
    </View>
  );
}

function Flag(props: { on: boolean; text: string; danger?: boolean }) {
  const active = props.danger ? props.on : props.on;
  const color = props.danger ? '#d93025' : '#1a7f37';
  return (
    <View style={[styles.flag, active && { backgroundColor: `${color}18`, borderColor: color }]}>
      <Text style={[styles.flagText, active && { color }]}>{props.text}</Text>
    </View>
  );
}

function Btn(props: {
  text: string;
  onPress: () => void;
  primary?: boolean;
  danger?: boolean;
  disabled?: boolean;
}) {
  return (
    <Pressable
      onPress={props.onPress}
      disabled={props.disabled}
      style={({ pressed }) => [
        styles.btn,
        props.primary && styles.btnPrimary,
        props.danger && styles.btnDanger,
        props.disabled && styles.btnDisabled,
        pressed && { opacity: 0.7 },
      ]}>
      <Text
        style={[
          styles.btnText,
          (props.primary || props.danger) && styles.btnTextLight,
          props.disabled && styles.btnTextDisabled,
        ]}>
        {props.text}
      </Text>
    </Pressable>
  );
}

/* ---------------- 样式 ---------------- */

const styles = StyleSheet.create({
  root: { flex: 1, backgroundColor: '#fff' },
  content: { padding: 16, paddingBottom: 32 },

  header: { flexDirection: 'row', justifyContent: 'space-between', alignItems: 'flex-start' },
  title: { fontSize: 22, fontWeight: '600', color: '#111' },
  sub: { marginTop: 4, fontSize: 12, color: '#6b7280' },

  chip: { paddingHorizontal: 10, paddingVertical: 5, borderRadius: 12, borderWidth: 1 },
  chipOk: { backgroundColor: '#e8f5ec', borderColor: '#1a7f37' },
  chipIdle: { backgroundColor: '#f3f4f6', borderColor: '#d1d5db' },
  chipText: { fontSize: 12, color: '#6b7280' },
  chipTextOk: { color: '#1a7f37', fontWeight: '500' },

  message: { marginTop: 8, fontSize: 12, color: '#d93025' },

  metrics: { flexDirection: 'row', marginTop: 18, gap: 10 },
  metric: {
    flex: 1,
    backgroundColor: '#f8f9fb',
    borderRadius: 12,
    paddingVertical: 12,
    paddingHorizontal: 10,
  },
  metricLabel: { fontSize: 11, color: '#6b7280' },
  metricValueRow: { flexDirection: 'row', alignItems: 'flex-end', marginTop: 6 },
  metricValue: { fontSize: 24, fontWeight: '600', color: '#111' },
  metricUnit: { fontSize: 12, color: '#6b7280', marginLeft: 3, marginBottom: 3 },
  metricSub: { fontSize: 11, color: '#9aa1ac', marginTop: 2 },
  dangerText: { color: '#d93025' },

  flags: { flexDirection: 'row', flexWrap: 'wrap', gap: 8, marginTop: 14 },
  flag: {
    paddingHorizontal: 9,
    paddingVertical: 4,
    borderRadius: 8,
    borderWidth: 1,
    borderColor: '#e5e7eb',
    backgroundColor: '#fff',
  },
  flagText: { fontSize: 11, color: '#9aa1ac' },

  pad: { alignItems: 'center', marginTop: 10 },
  padHint: { fontSize: 12, color: '#9aa1ac' },

  row: { flexDirection: 'row', gap: 10, marginTop: 12 },
  btn: {
    flex: 1,
    height: 46,
    borderRadius: 10,
    alignItems: 'center',
    justifyContent: 'center',
    backgroundColor: '#f2f4f7',
  },
  btnPrimary: { backgroundColor: '#2f6fed' },
  btnDanger: { backgroundColor: '#d93025' },
  btnDisabled: { backgroundColor: '#f2f4f7' },
  btnText: { fontSize: 15, color: '#374151', fontWeight: '500' },
  btnTextLight: { color: '#fff' },
  btnTextDisabled: { color: '#c3c8d0' },

  footer: { marginTop: 18, fontSize: 11, color: '#c3c8d0', textAlign: 'center' },
});

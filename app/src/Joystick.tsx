import React, { useMemo, useState } from 'react';
import { PanResponder, StyleSheet, Text, View } from 'react-native';

interface Props {
  size?: number;
  onChange: (throttle: number, steer: number) => void;
  onRelease: () => void;
}

/**
 * 虚拟摇杆：向上=前进，向左=左转
 * 输出 throttle / steer 均为 -100..100 的整数，与固件协议一致
 */
export default function Joystick({ size = 220, onChange, onRelease }: Props) {
  const [pos, setPos] = useState({ x: 0, y: 0 });
  const limit = size / 2 - 34;

  const responder = useMemo(
    () =>
      PanResponder.create({
        onStartShouldSetPanResponder: () => true,
        onMoveShouldSetPanResponder: () => true,
        onPanResponderTerminationRequest: () => false,

        onPanResponderMove: (_, g) => {
          let dx = g.dx;
          let dy = g.dy;

          // 限制在圆内
          const r = Math.hypot(dx, dy);
          if (r > limit) {
            dx = (dx / r) * limit;
            dy = (dy / r) * limit;
          }
          setPos({ x: dx, y: dy });

          // 归一化 + 死区（防止手抖导致车微微动）
          const dead = 0.12;
          const nx = dx / limit;
          const ny = dy / limit;
          const steer = Math.abs(nx) < dead ? 0 : Math.round(nx * 100);
          const throttle = Math.abs(ny) < dead ? 0 : Math.round(-ny * 100);

          onChange(throttle, steer);
        },

        onPanResponderRelease: () => {
          setPos({ x: 0, y: 0 });
          onRelease();
        },
        onPanResponderTerminate: () => {
          setPos({ x: 0, y: 0 });
          onRelease();
        },
      }),
    [limit, onChange, onRelease],
  );

  return (
    <View
      style={[styles.base, { width: size, height: size, borderRadius: size / 2 }]}
      {...responder.panHandlers}>
      <Text style={[styles.hint, styles.hintTop]}>前</Text>
      <Text style={[styles.hint, styles.hintBottom]}>后</Text>
      <Text style={[styles.hint, styles.hintLeft]}>左</Text>
      <Text style={[styles.hint, styles.hintRight]}>右</Text>

      <View
        style={[
          styles.knob,
          { transform: [{ translateX: pos.x }, { translateY: pos.y }] },
        ]}
      />
    </View>
  );
}

const styles = StyleSheet.create({
  base: {
    backgroundColor: '#f2f4f7',
    borderWidth: 1,
    borderColor: '#d6dae0',
    alignItems: 'center',
    justifyContent: 'center',
    marginVertical: 12,
  },
  knob: {
    width: 68,
    height: 68,
    borderRadius: 34,
    backgroundColor: '#2f6fed',
  },
  hint: {
    position: 'absolute',
    color: '#9aa1ac',
    fontSize: 12,
  },
  hintTop: { top: 8 },
  hintBottom: { bottom: 8 },
  hintLeft: { left: 10 },
  hintRight: { right: 10 },
});

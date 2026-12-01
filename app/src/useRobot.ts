import { useCallback, useEffect, useRef, useState } from 'react';
import { RobotLink, LinkStatus } from './ble';
import { Telemetry, Info, CMD_CLEAR_ODOM, CMD_CLEAR_FAULT, MODE_STOP, MODE_RUN } from './protocol';

export function useRobot() {
  const linkRef = useRef<RobotLink | null>(null);

  const [status, setStatus] = useState<LinkStatus>('idle');
  const [message, setMessage] = useState('');
  const [info, setInfo] = useState<Info | null>(null);
  const [tele, setTele] = useState<Telemetry | null>(null);

  const getLink = useCallback(() => {
    if (!linkRef.current) {
      const link = new RobotLink();
      link.onStatus = (s, m) => {
        setStatus(s);
        setMessage(m ?? '');
      };
      link.onInfo = setInfo;
      link.onTelemetry = setTele;
      linkRef.current = link;
    }
    return linkRef.current;
  }, []);

  useEffect(() => {
    return () => {
      linkRef.current?.destroy();
      linkRef.current = null;
    };
  }, []);

  const connect = useCallback(async () => {
    try {
      await getLink().connect();
    } catch {
      // 状态与错误信息已经通过 onStatus 回传
    }
  }, [getLink]);

  const disconnect = useCallback(async () => {
    await getLink().disconnect();
    setTele(null);
  }, [getLink]);

  /** 摇杆回调：throttle / steer 均为 -100..100 */
  const drive = useCallback(
    (throttle: number, steer: number) => {
      const idle = throttle === 0 && steer === 0;
      getLink().setInput({ mode: idle ? MODE_STOP : MODE_RUN, throttle, steer });
      if (idle) getLink().release();
    },
    [getLink],
  );

  const estop = useCallback(async () => {
    await getLink().estop();
  }, [getLink]);

  const clearOdom = useCallback(async () => {
    await getLink().sendCommand(CMD_CLEAR_ODOM);
  }, [getLink]);

  const clearFault = useCallback(async () => {
    await getLink().sendCommand(CMD_CLEAR_FAULT);
  }, [getLink]);

  return {
    status,
    message,
    info,
    tele,
    connect,
    disconnect,
    drive,
    estop,
    clearOdom,
    clearFault,
  };
}

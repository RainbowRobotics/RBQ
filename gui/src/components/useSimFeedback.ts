import { useEffect, useRef } from 'react';
import { Platform, Vibration } from 'react-native';
import { warnBeep } from '@/components/SignalStrength';

export function useSimFeedback(passed: number, result: object | null | undefined) {
  const prev = useRef(passed);
  useEffect(() => {
    if (passed > prev.current) {
      warnBeep(1047, 1);
      if (Platform.OS !== 'ios') Vibration.vibrate(30);
    }
    prev.current = passed;
  }, [passed]);
  useEffect(() => { if (result) { warnBeep(1568, 3); Vibration.vibrate(200); } }, [result]);
}

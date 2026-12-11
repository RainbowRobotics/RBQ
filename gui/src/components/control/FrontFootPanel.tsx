import { useCallback, useEffect, useRef, useState } from 'react';
import { AppState, Text, View } from 'react-native';
import { useTheme } from '@/theme';
import { ArmHoldButton } from '@/components/ArmHoldButton';
import { SBtn } from '@/components/panels/settings/common';
import { frontFootIk } from '@/lib/frontFootIk';
import { t } from '@/lib/i18n';

export function FrontFootPanel({ enabled }: { enabled: boolean }) {
  const { c, radius } = useTheme();
  const [speed, setSpeed] = useState(100);
  const speedRef = useRef(speed);
  speedRef.current = speed;
  const [held, setHeld] = useState<string | null>(null);
  const timer = useRef<ReturnType<typeof setInterval> | null>(null);
  const jogRequest = useRef<AbortController | null>(null);
  const stop = useCallback(() => {
    if (timer.current) {
      clearInterval(timer.current);
      timer.current = null;
      jogRequest.current?.abort();
      const request = new AbortController();
      jogRequest.current = request;
      frontFootIk.jointAxes([0, 0, 0], request.signal);
    }
    setHeld(null);
  }, []);
  const start = (axis: number, sign: number) => {
    if (!enabled) return;
    stop();
    const pulse = () => {
      const axes: [number, number, number] = [0, 0, 0];
      axes[axis] = sign * speedRef.current / 100;
      jogRequest.current?.abort();
      const request = new AbortController();
      jogRequest.current = request;
      frontFootIk.jointAxes(axes, request.signal);
    };
    setHeld(`${axis}:${sign}`);
    pulse();
    timer.current = setInterval(pulse, 100);
  };
  useEffect(() => { if (!enabled) stop(); }, [enabled, stop]);
  useEffect(() => {
    const appState = AppState.addEventListener('change', (state) => { if (state !== 'active') stop(); });
    if (typeof window !== 'undefined') window.addEventListener('blur', stop);
    return () => {
      appState.remove();
      stop();
      if (typeof window !== 'undefined') window.removeEventListener('blur', stop);
    };
  }, [stop]);
  return (
    <View style={{ flex: 1, gap: 6 }}>
      <View style={{ flexDirection: 'row', alignItems: 'center', gap: 8 }}>
        <Text style={{ color: c.text }}>{t('제어 속도')}: {speed}%</Text>
        <SBtn kind="ghost" icon="minus" label="−" disabled={!enabled || speed <= 10} onPress={() => setSpeed((s) => Math.max(10, s - 10))} />
        <SBtn kind="ghost" icon="plus" label="+" disabled={!enabled || speed >= 150} onPress={() => setSpeed((s) => Math.min(150, s + 10))} />
      </View>
      <View style={{ flex: 1, flexDirection: 'row', gap: 8 }}>
        {['Hip roll', 'Hip pitch', 'Knee pitch'].map((name, axis) => (
          <View key={name} style={{ flex: 1, gap: 4 }}>
            <Text style={{ color: c.text, fontSize: 12 }}>{name}</Text>
            <View style={{ flex: 1, flexDirection: 'row', gap: 4 }}>
              {([1, -1] as const).map((sign) => (
                <ArmHoldButton key={sign} label={`${name} ${sign > 0 ? '+' : '−'}`} disabled={!enabled}
                  held={held === `${axis}:${sign}`} onStart={() => start(axis, sign)} onEnd={stop}
                  style={{ flex: 1, minHeight: 44, alignItems: 'center', justifyContent: 'center',
                    borderWidth: 1, borderColor: c.line, borderRadius: radius.lg, backgroundColor: c.panel2 }}>
                  <Text style={{ color: c.text, fontSize: 20 }}>{sign > 0 ? '+' : '−'}</Text>
                </ArmHoldButton>
              ))}
            </View>
          </View>
        ))}
      </View>
    </View>
  );
}

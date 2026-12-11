import { useEffect, useMemo, useRef, useState } from 'react';
import { PanResponder, Platform, StyleSheet, View, type GestureResponderEvent } from 'react-native';
import Animated, { Easing, useAnimatedStyle, useSharedValue, withSequence, withTiming } from 'react-native-reanimated';
import Svg, { Circle, Line } from 'react-native-svg';
import { useTheme } from '@/theme';
import { HALO, INK, RC, Reticle, SentMarker } from '@/components/control/PtzAimLayer';
import { dragToStick, isTap, knobOffset, STICK_R, TAP_SLOP } from '@/lib/ptzGesture';

type Props = {
  aim: boolean;
  onStick: (x: number, y: number) => void;
  onPinch: (ratio: number) => void;
  onPinchEnd: (ratio: number) => void;
  onAim: (nx: number, ny: number) => void;
  onWheel?: (dir: 1 | -1) => void;
};

type Touch = { pageX: number; pageY: number };
const spread = (t: ArrayLike<Touch>) => (t.length >= 2 ? Math.hypot(t[0].pageX - t[1].pageX, t[0].pageY - t[1].pageY) : 0);

export function PtzVideoLayer({ aim, onStick, onPinch, onPinchEnd, onAim, onWheel }: Props) {
  const { c } = useTheme();
  const [size, setSize] = useState({ w: 0, h: 0 });
  const sizeRef = useRef(size);
  const [stick, setStick] = useState<{ x: number; y: number; dx: number; dy: number } | null>(null);
  const [sent, setSent] = useState<{ id: number; x: number; y: number }[]>([]);
  const seq = useRef(0);
  const g = useRef({ x: 0, y: 0, t: 0, mode: 'none' as 'none' | 'drag' | 'pinch', d0: 0, ratio: 1 });
  const cb = useRef({ aim, onStick, onPinch, onPinchEnd, onAim });
  cb.current = { aim, onStick, onPinch, onPinchEnd, onAim };

  const kick = useSharedValue(1);
  const retStyle = useAnimatedStyle(() => ({ transform: [{ scale: kick.value }] }));

  const pan = useMemo(() => {
    const end = (e: GestureResponderEvent | null, gs: { dx: number; dy: number } | null) => {
      const s = g.current;
      setStick(null);
      if (s.mode === 'pinch') cb.current.onPinchEnd(s.ratio);
      else if (s.mode === 'drag') cb.current.onStick(0, 0);
      else if (e && gs && cb.current.aim && isTap(Math.hypot(gs.dx, gs.dy), Date.now() - s.t)) {
        const { w, h } = sizeRef.current;
        if (w > 0 && h > 0 && s.x >= 0 && s.y >= 0 && s.x <= w && s.y <= h) {
          cb.current.onAim(s.x / w, s.y / h);
          const id = ++seq.current;
          setSent((v) => [...v, { id, x: s.x, y: s.y }]);
          kick.value = withSequence(withTiming(1.18, { duration: 110 }), withTiming(1, { duration: 260, easing: Easing.out(Easing.cubic) }));
        }
      }
      s.mode = 'none';
    };
    return PanResponder.create({
      onStartShouldSetPanResponder: () => true,
      onMoveShouldSetPanResponder: () => true,
      onPanResponderGrant: (e) => {
        g.current = { x: e.nativeEvent.locationX, y: e.nativeEvent.locationY, t: Date.now(), mode: 'none', d0: 0, ratio: 1 };
      },
      onPanResponderMove: (e, gs) => {
        const s = g.current;
        const touches = e.nativeEvent.touches as unknown as ArrayLike<Touch>;
        if (touches && touches.length >= 2) {
          if (s.mode === 'drag') { cb.current.onStick(0, 0); setStick(null); }
          const d = spread(touches);
          if (s.mode !== 'pinch') { s.mode = 'pinch'; s.d0 = d; s.ratio = 1; }
          if (s.d0 > 0 && d > 0) { s.ratio = d / s.d0; cb.current.onPinch(s.ratio); }
          return;
        }
        if (s.mode === 'pinch') return;
        if (s.mode === 'none' && Math.hypot(gs.dx, gs.dy) <= TAP_SLOP) return;
        s.mode = 'drag';
        const st = dragToStick(gs.dx, gs.dy);
        cb.current.onStick(st.x, st.y);
        setStick({ x: s.x, y: s.y, dx: gs.dx, dy: gs.dy });
      },
      onPanResponderRelease: (e, gs) => end(e, gs),
      onPanResponderTerminate: () => end(null, null),
      onPanResponderTerminationRequest: () => false,
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  const viewRef = useRef<View>(null);
  const wheelCb = useRef(onWheel);
  wheelCb.current = onWheel;
  useEffect(() => {
    if (Platform.OS !== 'web') return;
    const el = viewRef.current as unknown as HTMLElement | null;
    if (!el?.addEventListener) return;
    const h = (ev: WheelEvent) => { ev.preventDefault(); if (ev.deltaY) wheelCb.current?.(ev.deltaY < 0 ? 1 : -1); };
    el.addEventListener('wheel', h, { passive: false });
    return () => el.removeEventListener('wheel', h);
  }, []);
  useEffect(() => () => { if (g.current.mode === 'drag') cb.current.onStick(0, 0); }, []);

  const { w, h } = size;
  const k = stick ? knobOffset(stick.dx, stick.dy) : null;
  return (
    <View ref={viewRef} style={StyleSheet.absoluteFill} {...pan.panHandlers}
      onLayout={(e) => {
        const s = { w: e.nativeEvent.layout.width, h: e.nativeEvent.layout.height };
        sizeRef.current = s; setSize(s);
      }}>
      {stick && k && w > 0 && (
        <Svg pointerEvents="none" width={w} height={h} style={styles.abs}>
          <Circle cx={stick.x} cy={stick.y} r={STICK_R} stroke={HALO} strokeWidth={4} fill="rgba(255,255,255,0.08)" />
          <Circle cx={stick.x} cy={stick.y} r={STICK_R} stroke={INK} strokeWidth={1.8} fill="none" opacity={0.85} />
          <Line x1={stick.x} y1={stick.y} x2={stick.x + k.x} y2={stick.y + k.y} stroke={INK} strokeWidth={1.6} strokeDasharray="4 5" opacity={0.8} />
          <Circle cx={stick.x + k.x} cy={stick.y + k.y} r={20} fill="rgba(255,255,255,0.85)" stroke={HALO} strokeWidth={2} />
          <Circle cx={stick.x + k.x} cy={stick.y + k.y} r={6} fill={c.accent} />
        </Svg>
      )}
      {aim && w > 0 && (
        <Animated.View pointerEvents="none" style={[styles.abs, retStyle, { left: w / 2 - RC, top: h / 2 - RC, opacity: 0.85 }]}>
          <Reticle accent={c.accent} />
        </Animated.View>
      )}
      {sent.map((s) => (
        <SentMarker key={s.id} x={s.x} y={s.y} color={c.accent}
          onDone={() => setSent((v) => v.filter((m) => m.id !== s.id))} />
      ))}
    </View>
  );
}

const styles = StyleSheet.create({
  abs: { position: 'absolute', left: 0, top: 0 },
});

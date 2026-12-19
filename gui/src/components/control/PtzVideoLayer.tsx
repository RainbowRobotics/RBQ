import { Fragment, useEffect, useMemo, useRef, useState } from 'react';
import { PanResponder, Platform, StyleSheet, View, type GestureResponderEvent } from 'react-native';
import Animated, { Easing, useAnimatedStyle, useSharedValue, withSequence, withTiming } from 'react-native-reanimated';
import Svg, { Circle, Rect, Text as SvgText } from 'react-native-svg';
import { useTheme } from '@/theme';
import { HALO, INK, RC, Reticle, SentMarker } from '@/components/control/PtzAimLayer';
import { boxRatio, dragToStick, isTap, knobOffset, BOX_HOLD_MS, BOX_MIN, STICK_R, TAP_SLOP } from '@/lib/ptzGesture';
import { maskOnScreen, type PtzMask } from '@/lib/ptzPanel';

type Props = {
  aim: boolean;
  reticle?: boolean;
  onStick: (x: number, y: number) => void;
  onPinch: (ratio: number) => void;
  onPinchEnd: (ratio: number) => void;
  onAim: (nx: number, ny: number) => void;
  onBox: (nx: number, ny: number, ratio: number) => void;
  onWheel?: (dir: 1 | -1) => void;
  boxDraw?: 'mask' | 'track' | 'roi' | 'spot' | null;
  onDrawBox?: (box: [number, number, number, number] | null) => void;
  trackBox?: [number, number, number, number] | null;
  masks?: PtzMask[] | null;
};

type Touch = { pageX: number; pageY: number };
const spread = (t: ArrayLike<Touch>) => (t.length >= 2 ? Math.hypot(t[0].pageX - t[1].pageX, t[0].pageY - t[1].pageY) : 0);

export function PtzVideoLayer({ aim, reticle = true, onStick, onPinch, onPinchEnd, onAim, onBox, onWheel, boxDraw = null, onDrawBox, masks, trackBox }: Props) {
  const { c } = useTheme();
  const [size, setSize] = useState({ w: 0, h: 0 });
  const sizeRef = useRef(size);
  const [stick, setStick] = useState<{ x: number; y: number; dx: number; dy: number } | null>(null);
  const [sent, setSent] = useState<{ id: number; x: number; y: number }[]>([]);
  const seq = useRef(0);
  const g = useRef({ x: 0, y: 0, t: 0, mode: 'none' as 'none' | 'drag' | 'pinch' | 'box' | 'mask', d0: 0, ratio: 1 });
  const [box, setBox] = useState<{ x0: number; y0: number; x1: number; y1: number } | null>(null);
  const boxRef = useRef(box);
  const putBox = (b: typeof box) => { boxRef.current = b; setBox(b); };
  const holdTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const clearHold = () => { if (holdTimer.current) { clearTimeout(holdTimer.current); holdTimer.current = null; } };
  const cb = useRef({ aim, onStick, onPinch, onPinchEnd, onAim, onBox, boxDraw, onDrawBox });
  cb.current = { aim, onStick, onPinch, onPinchEnd, onAim, onBox, boxDraw, onDrawBox };

  const kick = useSharedValue(1);
  const retStyle = useAnimatedStyle(() => ({ transform: [{ scale: kick.value }] }));

  const pan = useMemo(() => {
    const mark = (x: number, y: number) => {
      const id = ++seq.current;
      setSent((v) => [...v, { id, x, y }]);
      kick.value = withSequence(withTiming(1.18, { duration: 110 }), withTiming(1, { duration: 260, easing: Easing.out(Easing.cubic) }));
    };
    const end = (e: GestureResponderEvent | null, gs: { dx: number; dy: number } | null) => {
      const s = g.current;
      clearHold();
      setStick(null);
      if (s.mode === 'box') {
        const b = boxRef.current;
        putBox(null);
        const bw = b ? Math.abs(b.x1 - b.x0) : 0, bh = b ? Math.abs(b.y1 - b.y0) : 0;
        const { w, h } = sizeRef.current;
        if (b && e && w > 0 && h > 0 && Math.min(bw, bh) >= BOX_MIN) {
          const cx = (b.x0 + b.x1) / 2, cy = (b.y0 + b.y1) / 2;
          cb.current.onBox(cx / w, cy / h, boxRatio(w, h, bw, bh));
          mark(cx, cy);
        }
      } else if (s.mode === 'mask' && cb.current.boxDraw === 'spot') {
        const b = boxRef.current;
        putBox(null);
        const { w, h } = sizeRef.current;
        cb.current.onDrawBox?.(b && e && w > 0 && h > 0 ? [b.x1 / w, b.y1 / h, b.x1 / w, b.y1 / h] : null);
      } else if (s.mode === 'mask') {
        const b = boxRef.current;
        putBox(null);
        const { w, h } = sizeRef.current;
        const ok = b && e && w > 0 && h > 0 && Math.min(Math.abs(b.x1 - b.x0), Math.abs(b.y1 - b.y0)) >= BOX_MIN;
        cb.current.onDrawBox?.(ok ? [b.x0 / w, b.y0 / h, b.x1 / w, b.y1 / h] : null);
      } else if (s.mode === 'pinch') cb.current.onPinchEnd(s.ratio);
      else if (s.mode === 'drag') cb.current.onStick(0, 0);
      else if (e && gs && cb.current.aim && isTap(Math.hypot(gs.dx, gs.dy), Date.now() - s.t)) {
        const { w, h } = sizeRef.current;
        if (w > 0 && h > 0 && s.x >= 0 && s.y >= 0 && s.x <= w && s.y <= h) {
          cb.current.onAim(s.x / w, s.y / h);
          mark(s.x, s.y);
        }
      }
      s.mode = 'none';
    };
    return PanResponder.create({
      onStartShouldSetPanResponder: () => true,
      onMoveShouldSetPanResponder: () => true,
      onPanResponderGrant: (e) => {
        const s: typeof g.current = { x: e.nativeEvent.locationX, y: e.nativeEvent.locationY, t: Date.now(), mode: 'none', d0: 0, ratio: 1 };
        g.current = s;
        clearHold();
        if (cb.current.boxDraw) {
          s.mode = 'mask';
          putBox({ x0: s.x, y0: s.y, x1: s.x, y1: s.y });
        } else if (cb.current.aim) {
          holdTimer.current = setTimeout(() => {
            holdTimer.current = null;
            if (g.current === s && g.current.mode === 'none' && cb.current.aim) {
              g.current.mode = 'box';
              putBox({ x0: s.x, y0: s.y, x1: s.x, y1: s.y });
            }
          }, BOX_HOLD_MS);
        }
      },
      onPanResponderMove: (e, gs) => {
        const s = g.current;
        const touches = e.nativeEvent.touches as unknown as ArrayLike<Touch>;
        if (touches && touches.length >= 2) {
          clearHold();
          if (s.mode === 'drag') { cb.current.onStick(0, 0); setStick(null); }
          if (s.mode === 'box' || s.mode === 'mask') putBox(null);
          const d = spread(touches);
          if (s.mode !== 'pinch') { s.mode = 'pinch'; s.d0 = d; s.ratio = 1; }
          if (s.d0 > 0 && d > 0) { s.ratio = d / s.d0; cb.current.onPinch(s.ratio); }
          return;
        }
        if (s.mode === 'pinch') return;
        if (s.mode === 'box' || s.mode === 'mask') {
          const { w, h } = sizeRef.current;
          putBox({ x0: s.x, y0: s.y, x1: Math.min(w, Math.max(0, s.x + gs.dx)), y1: Math.min(h, Math.max(0, s.y + gs.dy)) });
          return;
        }
        if (s.mode === 'none' && Math.hypot(gs.dx, gs.dy) <= TAP_SLOP) return;
        clearHold();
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
  useEffect(() => () => { clearHold(); if (g.current.mode === 'drag') cb.current.onStick(0, 0); }, []); // eslint-disable-line react-hooks/exhaustive-deps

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
          <Circle cx={stick.x} cy={stick.y} r={STICK_R} stroke={INK} strokeWidth={1} fill="none" opacity={0.35} />
          <Circle cx={stick.x} cy={stick.y} r={3} fill={INK} opacity={0.4} />
          <Circle cx={stick.x + k.x} cy={stick.y + k.y} r={9} fill="rgba(255,255,255,0.35)" stroke={HALO} strokeWidth={1} strokeOpacity={0.5} />
        </Svg>
      )}
      {!!masks?.length && w > 0 && (
        <Svg pointerEvents="none" width={w} height={h} style={styles.abs}>
          {masks.filter(maskOnScreen).map((m) => (
            <Fragment key={m.n}>
              <Rect x={m.x1 * w} y={m.y1 * h} width={(m.x2 - m.x1) * w} height={(m.y2 - m.y1) * h}
                stroke={INK} strokeWidth={1.5} strokeDasharray="6 4" fill="none" />
              <SvgText x={m.x1 * w + 6} y={m.y1 * h + 18} fill={HALO} stroke={HALO} strokeWidth={3} fontSize={15} fontWeight="bold">{String(m.n)}</SvgText>
              <SvgText x={m.x1 * w + 6} y={m.y1 * h + 18} fill={INK} fontSize={15} fontWeight="bold">{String(m.n)}</SvgText>
            </Fragment>
          ))}
        </Svg>
      )}
      {trackBox && w > 0 && (
        <Svg pointerEvents="none" width={w} height={h} style={styles.abs}>
          <Rect x={trackBox[0] * w} y={trackBox[1] * h} width={(trackBox[2] - trackBox[0]) * w} height={(trackBox[3] - trackBox[1]) * h}
            stroke={HALO} strokeWidth={4} fill="none" />
          <Rect x={trackBox[0] * w} y={trackBox[1] * h} width={(trackBox[2] - trackBox[0]) * w} height={(trackBox[3] - trackBox[1]) * h}
            stroke={c.accent} strokeWidth={2} fill="none" />
        </Svg>
      )}
      {box && w > 0 && boxDraw !== 'spot' && (
        <Svg pointerEvents="none" width={w} height={h} style={styles.abs}>
          <Rect x={Math.min(box.x0, box.x1)} y={Math.min(box.y0, box.y1)} width={Math.abs(box.x1 - box.x0)} height={Math.abs(box.y1 - box.y0)}
            stroke={HALO} strokeWidth={4} fill={boxDraw === 'mask' ? 'rgba(128,128,128,0.6)' : 'rgba(255,255,255,0.08)'} />
          <Rect x={Math.min(box.x0, box.x1)} y={Math.min(box.y0, box.y1)} width={Math.abs(box.x1 - box.x0)} height={Math.abs(box.y1 - box.y0)}
            stroke={INK} strokeWidth={1.8} fill="none" />
          <Circle cx={box.x0} cy={box.y0} r={5} fill={INK} stroke={HALO} strokeWidth={2} />
        </Svg>
      )}
      {aim && reticle && w > 0 && (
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

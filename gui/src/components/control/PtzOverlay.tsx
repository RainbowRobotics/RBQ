import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { View, Text, StyleSheet, Pressable, PanResponder, useWindowDimensions } from 'react-native';
import Animated, { useAnimatedStyle, useSharedValue } from 'react-native-reanimated';
import { Gesture, GestureDetector } from 'react-native-gesture-handler';
import Svg, { Circle, Line, Path, Rect } from 'react-native-svg';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { PtzVideoLayer } from '@/components/control/PtzVideoLayer';
import { Slider } from '@/components/ui/controls';
import { ptz } from '@/lib/vision';
import { useViewport } from '@/store/viewport';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { t } from '@/lib/i18n';
import { isPcEnvironment } from '@/lib/keyboard/mode';
import { useSettings } from '@/store/settings';
import { useDeviceToggles } from '@/store/deviceToggles';
import { useHasPtz } from '@/store/capability';
import { usePtzQcBusyWatch } from '@/store/ptzQc';
import { usePtzStatePoll, usePtzView } from '@/store/ptzState';
import { ptzPad, usePtzPad } from '@/store/ptzPad';
import { Modal } from '@/components/ui/overlays';
import { EditField, SBtn } from '@/components/panels/settings/common';
import {
  ptzStatusLine, zoomText, addPreset, renamePreset, removePreset, focusResendDue, boxBounds, MAX_PRESETS, type PtzPreset,
} from '@/lib/ptzPanel';
import { ZOOMS, fineCurve, pinchSpeed, pinchStep, rulerSpeed, stepAt, panToMapDeg } from '@/lib/ptzGesture';

export const PTZ_SOURCE_KEYS = ['cctv', 'thermal', 'ptzmix'] as const;
export const isPtzSourceKey = (k: string) => (PTZ_SOURCE_KEYS as readonly string[]).includes(k);

const TOP_MIN = 56;
const BOTTOM_DOCK = 80;
const EDGE = 8;
const BAR_H = 48;
const PILL_W = 38;
const ZOOM_HOLD_SPEED = 2;
const WHEEL_MS = 250;
const LONG_MS = 300;
const PAN_LIMIT_DEG = 175;
const TILT_UP_DEG = 90;
const TILT_DOWN_DEG = 23;

const TILT_Y = (up: number) => -14 + (28 * (TILT_UP_DEG - Math.max(-TILT_DOWN_DEG, Math.min(TILT_UP_DEG, up)))) / (TILT_UP_DEG + TILT_DOWN_DEG);
function MiniMap({ deg, tilt, size = 34, accent }: { deg: number | null; tilt?: number | null; size?: number; accent: string }) {
  const ty = tilt == null ? null : TILT_Y(tilt);
  return (
    <Svg width={size + (ty == null ? 0 : 8)} height={size} viewBox={`-20 -20 ${ty == null ? 40 : 48} 40`}>
      <Circle r={19} fill="rgba(255,255,255,0.08)" stroke="rgba(255,255,255,0.35)" />
      <Path d={`M${19 * Math.sin((PAN_LIMIT_DEG * Math.PI) / 180)} ${-19 * Math.cos((PAN_LIMIT_DEG * Math.PI) / 180)} A19 19 0 0 1 ${-19 * Math.sin((PAN_LIMIT_DEG * Math.PI) / 180)} ${-19 * Math.cos((PAN_LIMIT_DEG * Math.PI) / 180)}`}
        stroke="#ff5a4f" strokeWidth={3.5} fill="none" strokeLinecap="round" />
      {deg != null && <Path d="M0 0 L-9 -17 A19 19 0 0 1 9 -17 Z" fill={accent} opacity={0.8} transform={`rotate(${deg})`} />}
      <Rect x={-4.5} y={-7} width={9} height={14} rx={3} fill="#fff" />
      <Path d="M-2.5 -4 L0 -6.5 L2.5 -4" stroke="#111" strokeWidth={1.4} fill="none" />
      {ty != null && (
        <>
          <Line x1={24} y1={-14} x2={24} y2={14} stroke="rgba(255,255,255,0.35)" strokeWidth={2} strokeLinecap="round" />
          <Line x1={21.5} y1={TILT_Y(0)} x2={26.5} y2={TILT_Y(0)} stroke="rgba(255,255,255,0.5)" strokeWidth={1.2} />
          <Circle cx={24} cy={ty} r={3} fill={accent} />
        </>
      )}
    </Svg>
  );
}

function RoundBtn({ label, a11y, on, onPress, onLongPress, onPressIn, onPressOut, w = 34 }: {
  label: string; a11y?: string; on?: boolean; w?: number;
  onPress?: () => void; onLongPress?: () => void; onPressIn?: () => void; onPressOut?: () => void;
}) {
  const { c } = useTheme();
  return (
    <Pressable onPress={onPress} onLongPress={onLongPress} onPressIn={onPressIn} onPressOut={onPressOut} delayLongPress={LONG_MS}
      accessibilityRole="button" accessibilityLabel={a11y ?? label} hitSlop={4}
      style={({ pressed }) => [styles.round, { minWidth: w, borderColor: on ? c.accent : 'rgba(255,255,255,0.3)',
        backgroundColor: on ? 'rgba(77,156,245,0.3)' : pressed ? 'rgba(255,255,255,0.2)' : 'transparent' }]}>
      <Text numberOfLines={1} style={styles.roundTxt}>{label}</Text>
    </Pressable>
  );
}

export function PtzOverlay() {
  const { c, radius } = useTheme();
  const vpKey = useViewport((s) => s.key);
  const sens = useViewport((s) => s.ptzSens);
  const setSens = useViewport((s) => s.setPtzSens);
  const zi = Math.max(0, ZOOMS.indexOf(useDeviceToggles((s) => s.ptzZoom) as (typeof ZOOMS)[number]));
  const ziRef = useRef(zi);
  ziRef.current = zi;
  const setZi = (i: number) => useDeviceToggles.setState({ ptzZoom: ZOOMS[i] });
  const faceTemp = useDeviceToggles((s) => s.ptzFaceTemp);
  const setFaceTemp = (v: boolean) => useDeviceToggles.setState({ ptzFaceTemp: v });

  const isMix = vpKey === 'ptzmix';
  const aimAvail = vpKey === 'cctv';
  const viewMode = useViewport((s) => s.viewMode);
  const hasPtz = useHasPtz();
  const ptzView = usePtzView();
  const supported = ptzView.supported === true;
  const shown = isPtzSourceKey(vpKey) && (hasPtz || supported) && !viewMode;
  const qcBusy = usePtzQcBusyWatch(shown);
  usePtzStatePoll(shown);
  const st = ptzView.state;
  const gone = supported && (ptzView.gone || st?.online === false);
  const locked = qcBusy || gone;
  const presets = useDeviceToggles((s) => s.ptzPresets);
  const [edit, setEdit] = useState<{ i: number; name: string } | null>(null);
  const folded = useSettings((s) => !!s.panelCollapsed.ptzBar);
  const setFolded = (v: boolean) => { if (v !== folded) useSettings.getState().togglePanelCollapsed('ptzBar'); };
  const [pop, setPop] = useState<null | 'focus' | 'presets' | 'sens'>(null);
  const [ruler, setRuler] = useState(false);
  const [hint, setHint] = useState(false);
  const padOn = usePtzPad((s) => s.on);
  const pc = useMemo(() => isPcEnvironment(), []);

  const [sendFailed, setSendFailed] = useState(false);
  const failTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const sent = useCallback((ok: boolean) => {
    if (ok) return;
    setSendFailed(true);
    if (failTimer.current) clearTimeout(failTimer.current);
    failTimer.current = setTimeout(() => setSendFailed(false), 3000);
  }, []);
  useEffect(() => () => { if (failTimer.current) clearTimeout(failTimer.current); }, []);

  useEffect(() => { ptzPad.setAvailable(shown && !locked); }, [shown, locked]);
  useEffect(() => () => ptzPad.setAvailable(false), []);
  useEffect(() => {
    if (!shown) return;
    const st_ = useSettings.getState();
    if (st_.ptzHintSeen >= 3) return;
    st_.bumpPtzHint();
    setHint(true);
    const id = setTimeout(() => setHint(false), 5000);
    return () => clearTimeout(id);
  }, [shown]);

  const axes = useRef({ x: 0, y: 0 });
  const zoomVel = useRef(0);
  const wheel = useRef({ dir: 0, until: 0 });
  const padTrig = useRef({ lt: false, rt: false });
  const focusHold = useRef({ mode: 0, at: 0 });
  const focusStop = () => { if (focusHold.current.mode) { focusHold.current.mode = 0; ptz.focus(0); } };
  const wasMoving = useRef(false);
  const [picked, setPicked] = useState<{ i: number; at: number } | null>(null);
  const pickZoom = useCallback((idx: number) => {
    const i = Math.max(0, Math.min(ZOOMS.length - 1, idx));
    setPicked({ i, at: Date.now() });
    useDeviceToggles.setState({ ptzZoom: ZOOMS[i] });
    sent(ptz.zoomX(ZOOMS[i]));
  }, [sent]);
  useEffect(() => {
    if (!locked) return;
    axes.current = { x: 0, y: 0 }; zoomVel.current = 0; wheel.current.until = 0; focusStop(); setRuler(false); setPop(null);
  }, [locked]); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => {
    if (!shown) return;
    const id = setInterval(() => {
      const p = usePtzPad.getState();
      let { x, y } = axes.current;
      if (x === 0 && y === 0 && p.on) { x = p.x; y = p.y; }
      let z = zoomVel.current;
      if (z === 0 && Date.now() < wheel.current.until) z = wheel.current.dir * ZOOM_HOLD_SPEED;
      if (z === 0 && p.on) z = Math.round((p.rt - p.lt) * 4);
      if (!supported) {
        z = 0;
        const lt = p.on && p.lt > 0.5, rt = p.on && p.rt > 0.5;
        if (rt && !padTrig.current.rt) pickZoom(ziRef.current + 1);
        if (lt && !padTrig.current.lt) pickZoom(ziRef.current - 1);
        padTrig.current = { lt, rt };
      }
      const moving = x !== 0 || y !== 0 || z !== 0;
      if (moving) { const fc = fineCurve(x, y); sent(ptz.velocity(-fc.x * sens, -fc.y * sens, z)); wasMoving.current = true; }
      else if (wasMoving.current) { sent(ptz.velocity(0, 0, 0)); wasMoving.current = false; }
      const f = focusHold.current;
      if (focusResendDue(f.mode, f.at, Date.now())) { f.at = Date.now(); sent(ptz.focus(f.mode as 1 | 2)); }
    }, 40);
    return () => {
      clearInterval(id);
      if (wasMoving.current) { ptz.velocity(0, 0, 0); wasMoving.current = false; }
      if (focusHold.current.mode) { focusHold.current.mode = 0; ptz.focus(0); }
    };
  }, [shown, sens, sent, supported, pickZoom]);

  useEffect(() => {
    if (!isMix && faceTemp) { setFaceTemp(false); ptz.faceTemp(false); }
  }, [isMix]); // eslint-disable-line react-hooks/exhaustive-deps

  const win = useWindowDimensions();
  const insets = useSafeAreaInsets();
  const low = win.height < 500;
  const top = low ? TOP_MIN + 2 : win.height - BOTTOM_DOCK - insets.bottom - BAR_H - 14;
  const dx = useSharedValue(0);
  const dy = useSharedValue(0);
  const start = useSharedValue({ x: 0, y: 0 });
  const bounds = useSharedValue({ minX: -1e4, maxX: 1e4, minY: -1e4, maxY: 1e4 });
  const [size, setSize] = useState({ w: 400, h: BAR_H });
  const barRef = useRef<View>(null);
  const [origin, setOrigin] = useState<{ x: number; y: number } | null>(null);
  const [openUp, setOpenUp] = useState(!low);
  const measureOrigin = useCallback(() => {
    barRef.current?.measureInWindow((x, y) => setOrigin((o) => (o && Math.abs(o.x - x) < 1 && Math.abs(o.y - y) < 1 ? o : { x, y })));
  }, []);
  useEffect(() => { measureOrigin(); }, [win.width, win.height, top, folded, measureOrigin]);
  useEffect(() => {
    if (origin) bounds.value = boxBounds(win.width, win.height, origin.x, origin.y, size.w, size.h, EDGE, TOP_MIN);
  }, [win.width, win.height, origin, size.w, size.h]); // eslint-disable-line react-hooks/exhaustive-deps
  const drag = Gesture.Pan()
    .runOnJS(true)
    .onStart(() => {
      const b = bounds.value;
      start.value = { x: Math.min(b.maxX, Math.max(b.minX, dx.value)), y: Math.min(b.maxY, Math.max(b.minY, dy.value)) };
    })
    .onUpdate((e) => {
      const b = bounds.value;
      dx.value = Math.min(b.maxX, Math.max(b.minX, start.value.x + e.translationX));
      dy.value = Math.min(b.maxY, Math.max(b.minY, start.value.y + e.translationY));
    })
    .onEnd(() => {
      if (origin) setOpenUp(origin.y + dy.value > win.height / 2);
      useSettings.getState().setPtzBarPos({ x: dx.value, y: dy.value });
    });
  const barStyle = useAnimatedStyle(() => {
    const b = bounds.value;
    return { transform: [
      { translateX: Math.min(b.maxX, Math.max(b.minX, dx.value)) },
      { translateY: Math.min(b.maxY, Math.max(b.minY, dy.value)) },
    ] };
  });
  const lowRef = useRef<boolean | null>(null);
  useEffect(() => {
    const saved = useSettings.getState().ptzBarPos;
    const first = lowRef.current === null;
    lowRef.current = low;
    if (first && saved) { dx.value = saved.x; dy.value = saved.y; setOpenUp(origin ? origin.y + saved.y > win.height / 2 : !low); return; }
    setOpenUp(!low); dy.value = 0; dx.value = 0;
    if (!first) useSettings.getState().setPtzBarPos(null);
  }, [low]); // eslint-disable-line react-hooks/exhaustive-deps

  const zoneTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const zone = useRef({ ruler: false, moved: 0 });
  const supportedRef = useRef(supported);
  supportedRef.current = supported;
  const zonePan = useMemo(() => PanResponder.create({
    onStartShouldSetPanResponder: () => true,
    onMoveShouldSetPanResponder: () => true,
    onPanResponderTerminationRequest: () => false,
    onPanResponderGrant: (e) => {
      const x0 = e.nativeEvent.locationX;
      zone.current = { ruler: false, moved: 0 };
      if (zoneTimer.current) clearTimeout(zoneTimer.current);
      if (supportedRef.current) {
        zoneTimer.current = setTimeout(() => {
          if (zone.current.moved <= 10) { zone.current.ruler = true; setRuler(true); }
        }, LONG_MS);
      }
      (zone.current as { x0?: number }).x0 = x0;
    },
    onPanResponderMove: (_e, gs) => {
      zone.current.moved = Math.max(zone.current.moved, Math.hypot(gs.dx, gs.dy));
      if (zone.current.ruler) zoomVel.current = rulerSpeed(gs.dx);
    },
    onPanResponderRelease: (_e, gs) => {
      if (zoneTimer.current) clearTimeout(zoneTimer.current);
      if (zone.current.ruler) { zoomVel.current = 0; setRuler(false); return; }
      if (Math.hypot(gs.dx, gs.dy) > 10) return;
      const x0 = (zone.current as { x0?: number }).x0 ?? -1;
      if (x0 >= 0) pickZoom(Math.floor(x0 / PILL_W));
    },
    onPanResponderTerminate: () => {
      if (zoneTimer.current) clearTimeout(zoneTimer.current);
      zoomVel.current = 0; setRuler(false);
    },
  }), [pickZoom]);
  useEffect(() => () => { if (zoneTimer.current) clearTimeout(zoneTimer.current); }, []);

  if (!shown) return null;

  const rz = st?.zoom ?? null;
  const onStep = picked && Date.now() - picked.at < 1500 ? picked.i : rz != null ? stepAt(rz) : zi;
  const zoomLabel = rz != null ? zoomText(rz) : `${ZOOMS[zi]}x`;
  const mapDeg = supported ? panToMapDeg(st?.pan ?? null) : null;
  const tiltUpDeg = supported && st?.tilt != null ? (-st.tilt * 180) / Math.PI : null;
  const atPanEnd = mapDeg != null && Math.abs(mapDeg) >= PAN_LIMIT_DEG - 3;
  const atTiltEnd = tiltUpDeg != null && (tiltUpDeg >= TILT_UP_DEG - 2 || tiltUpDeg <= -TILT_DOWN_DEG + 2);
  const line = ptzStatusLine({ gone, state: supported ? st : null, sendFailed });
  const canSave = !gone && addPreset(presets, st) != null;
  const setPresets = (v: PtzPreset[]) => useDeviceToggles.setState({ ptzPresets: v });
  const savePreset = () => { const v = addPreset(presets, st); if (v) setPresets(v); };
  const recall = (p: PtzPreset) => sent(ptz.goTo(p.pan, p.tilt, p.zoom));
  const center = () => { sent(ptz.returnCenter()); setZi(0); setPop(null); };
  const focusHoldBtn = (label: string, a11y: string, mode: 1 | 2) => (
    <RoundBtn label={label} a11y={a11y} w={44}
      onPressIn={() => { focusHold.current = { mode, at: Date.now() }; sent(ptz.focus(mode)); }} onPressOut={focusStop} />
  );
  const hintText = aimAvail
    ? (pc ? t('끌기 = 팬·틸트 · 휠 = 줌 · 클릭 = 그 자리 조준') : t('끌기 = 팬·틸트 · 두 손가락 = 줌 · 탭 = 그 자리 조준'))
    : (pc ? t('끌기 = 팬·틸트 · 휠 = 줌') : t('끌기 = 팬·틸트 · 두 손가락 = 줌'));

  const chips = (
    <View pointerEvents="none" style={styles.chips}>
      {qcBusy && (
        <View style={[styles.chip, { backgroundColor: 'rgba(77,156,245,0.85)' }]}>
          <Icon name="ptz" size={13} color="#fff" />
          <Text style={styles.chipTxt}>{t('PTZ 점검 중 — 끝날 때까지 PTZ 를 움직일 수 없습니다')}</Text>
        </View>
      )}
      {!!line && !qcBusy && (
        <View style={[styles.chip, { backgroundColor: 'rgba(0,0,0,0.6)' }]}>
          <Text style={[styles.chipTxt, { color: c.amberTx }]} numberOfLines={2}>{t(line.key).replace('{code}', String(line.code ?? ''))}</Text>
        </View>
      )}
      {padOn && !locked && (
        <View style={[styles.chip, { backgroundColor: 'rgba(77,156,245,0.85)' }]}>
          <Icon name="gamepad" size={13} color="#fff" />
          <Text style={styles.chipTxt}>{t('패드 PTZ 모드 — 오른쪽 스틱 = 팬·틸트 · L2/R2 = 줌 · SELECT = 끄기')}</Text>
        </View>
      )}
      {atPanEnd && !locked && (
        <View style={[styles.chip, { backgroundColor: 'rgba(0,0,0,0.6)' }]}>
          <Text style={[styles.chipTxt, { color: c.amberTx }]}>{t('팬 끝 — 뒤쪽은 막혀 있어 반대로 돌아서 갑니다')}</Text>
        </View>
      )}
      {atTiltEnd && !locked && (
        <View style={[styles.chip, { backgroundColor: 'rgba(0,0,0,0.6)' }]}>
          <Text style={[styles.chipTxt, { color: c.amberTx }]}>{t('틸트 끝 — 위 90°·아래 23° 까지만 돕니다')}</Text>
        </View>
      )}
      {hint && !locked && !padOn && !line && !folded && (
        <View style={[styles.chip, { backgroundColor: 'rgba(0,0,0,0.5)' }]}>
          <Text style={styles.chipTxt}>{hintText}</Text>
        </View>
      )}
    </View>
  );

  const popover = pop && !locked && (
    <View style={[styles.pop, openUp ? { bottom: size.h + 8 } : { top: size.h + 8 }, { borderRadius: radius.md }]}>
      {pop === 'focus' && (
        <View style={styles.popRow}>
          <Text style={styles.popLab}>{t('초점')}</Text>
          {focusHoldBtn(t('근'), t('초점 가까이'), 1)}
          {focusHoldBtn(t('원'), t('초점 멀리'), 2)}
          <RoundBtn label={t('자동')} a11y={t('자동 초점')} w={44} onPress={() => sent(ptz.focus(3))} />
        </View>
      )}
      {pop === 'presets' && (
        <View style={[styles.popRow, { flexWrap: 'wrap', maxWidth: 360 }]}>
          {presets.map((p, i) => (
            <RoundBtn key={i} label={p.name} a11y={t('프리셋 {n}').replace('{n}', p.name)} w={44}
              onPress={() => recall(p)} onLongPress={() => setEdit({ i, name: p.name })} />
          ))}
          {presets.length < MAX_PRESETS && (
            <RoundBtn label={t('+ 현재 위치 저장')} onPress={canSave ? savePreset : undefined} />
          )}
        </View>
      )}
      {pop === 'sens' && (
        <View style={[styles.popRow, { width: 260 }]}>
          <Text style={styles.popLab}>{t('감도')}</Text>
          <View style={{ flex: 1 }}>
            <Slider width="100%" value={sens * 100} onChange={(v) => setSens(Math.max(10, v) / 100)} />
          </View>
          <Text style={[styles.popLab, { width: 36, textAlign: 'right' }]}>{`${Math.round(sens * 100)}%`}</Text>
        </View>
      )}
    </View>
  );

  const grip = (
    <GestureDetector gesture={drag}>
      <View style={styles.grip} accessibilityLabel={t('PTZ 띠 옮기기')}>
        <Svg width={10} height={16}>
          {[2, 8, 14].map((y) => [2, 8].map((x) => <Circle key={`${x}${y}`} cx={x} cy={y} r={1.6} fill="rgba(255,255,255,0.75)" />))}
        </Svg>
      </View>
    </GestureDetector>
  );

  const bar = folded ? (
    <View style={[styles.bar, { paddingHorizontal: 6 }]}>
      <Pressable onPress={() => setFolded(false)} accessibilityRole="button" accessibilityLabel={t('PTZ 펼치기')} style={styles.inline}>
        <MiniMap deg={mapDeg} size={28} accent={c.accent} />
        <Text style={styles.zoomVal}>{zoomLabel}</Text>
        <Icon name="maximize" size={14} color="#fff" />
      </Pressable>
      {grip}
    </View>
  ) : (
    <View style={styles.bar}>
      <View pointerEvents={locked ? 'none' : 'auto'} style={[styles.inline, { opacity: locked ? 0.35 : 1 }]}>
        <Pressable onPress={center} onLongPress={() => setPop(pop === 'sens' ? null : 'sens')} delayLongPress={LONG_MS}
          accessibilityRole="button" accessibilityLabel={t('PTZ 가운데로(길게 누르면 감도)')} hitSlop={4}>
          <MiniMap deg={mapDeg} tilt={tiltUpDeg} accent={c.accent} />
        </Pressable>
        <View style={styles.sep} />
        <View {...zonePan.panHandlers} style={{ width: PILL_W * ZOOMS.length, height: 34 }}
          accessibilityLabel={t('줌 배율 — 길게 누른 채 밀면 연속 줌')}>
          {ruler ? (
            <View style={{ flex: 1, justifyContent: 'center' }}>
              <Svg width={PILL_W * ZOOMS.length} height={20}>
                {Array.from({ length: 21 }, (_, i) => {
                  const x = 16 + (i * (PILL_W * ZOOMS.length - 32)) / 20;
                  return <Line key={i} x1={x} y1={i % 5 ? 8 : 2} x2={x} y2={18} stroke="#fff" strokeOpacity={i % 5 ? 0.45 : 0.9} strokeWidth={1.4} />;
                })}
                <Line x1={(PILL_W * ZOOMS.length) / 2} y1={0} x2={(PILL_W * ZOOMS.length) / 2} y2={20} stroke="#ffd400" strokeWidth={2} />
              </Svg>
              <View style={styles.rulerVal}><Text style={styles.rulerValTxt}>{zoomLabel}</Text></View>
              <Text style={[styles.rulerEnd, { left: 0 }]}>−</Text>
              <Text style={[styles.rulerEnd, { right: 0 }]}>+</Text>
            </View>
          ) : (
            <View style={[styles.inline, { gap: 0 }]}>
              {ZOOMS.map((z, i) => (
                <View key={z} style={[styles.pill, i === onStep && styles.pillOn]}>
                  <Text style={[styles.pillTxt, i === onStep && { color: '#111' }]}>{`${z}x`}</Text>
                </View>
              ))}
            </View>
          )}
        </View>
        {onStep < 0 && !ruler && <Text style={styles.zoomVal}>{zoomLabel}</Text>}
        {(supported || isMix) && <View style={styles.sep} />}
        {supported && (
          <RoundBtn label="AF" a11y={t('자동 초점(길게 누르면 근·원)')} on={pop === 'focus'}
            onPress={() => sent(ptz.focus(3))} onLongPress={() => setPop(pop === 'focus' ? null : 'focus')} />
        )}
        {supported && (
          <RoundBtn label="★" a11y={t('PTZ 프리셋')} on={pop === 'presets'} onPress={() => setPop(pop === 'presets' ? null : 'presets')} />
        )}
        {isMix && (
          <RoundBtn label={`FaceTemp ${faceTemp ? 'ON' : 'OFF'}`} on={faceTemp} w={90}
            onPress={() => { const nv = !faceTemp; setFaceTemp(nv); sent(ptz.faceTemp(nv)); }} />
        )}
      </View>
      <View style={styles.sep} />
      <Pressable onPress={() => { setFolded(true); setPop(null); }} accessibilityRole="button" accessibilityLabel={t('PTZ 접기')} hitSlop={6} style={styles.iconBtn}>
        <Icon name="minimize" size={14} color="#fff" />
      </Pressable>
      {grip}
    </View>
  );

  return (
    <>
      {!locked && (
        <PtzVideoLayer aim={aimAvail}
          onStick={(x, y) => { axes.current = { x, y }; }}
          onPinch={(r) => { if (supported) zoomVel.current = pinchSpeed(r); }}
          onPinchEnd={(r) => { if (supported) zoomVel.current = 0; else pickZoom(pinchStep(ziRef.current, r)); }}
          onAim={(nx, ny) => sent(ptz.aimAt(nx, ny))}
          onWheel={(dir) => {
            if (supported) wheel.current = { dir, until: Date.now() + WHEEL_MS };
            else if (Date.now() > wheel.current.until) { wheel.current.until = Date.now() + 350; pickZoom(ziRef.current + dir); }
          }} />
      )}
      <View pointerEvents="box-none" style={[styles.wrap, { top }]}>
        <Animated.View ref={barRef} onLayout={(e) => {
          const { width, height } = e.nativeEvent.layout;
          if (Math.abs(width - size.w) > 1 || Math.abs(height - size.h) > 1) setSize({ w: width, h: height });
          measureOrigin();
        }} style={[barStyle, { alignItems: 'center' }]}>
          {openUp && <View style={[styles.chipsWrap, { bottom: size.h + 8 }]} pointerEvents="none">{!pop && !ruler && chips}</View>}
          <View style={[styles.barBg, { borderRadius: BAR_H / 2 }]}>{bar}</View>
          {!openUp && <View style={[styles.chipsWrap, { top: size.h + 8 }]} pointerEvents="none">{!pop && !ruler && chips}</View>}
          {popover}
        </Animated.View>
      </View>
      {edit && (
        <Modal onClose={() => setEdit(null)}>
          <View style={[styles.edit, { backgroundColor: c.panel, borderColor: c.line, borderRadius: radius.md }]}>
            <Text style={{ color: c.text, fontSize: 13, fontWeight: '700', marginBottom: 12 }}>{t('PTZ 프리셋')}</Text>
            <EditField label={t('이름')} value={edit.name} onChangeText={(v) => setEdit({ ...edit, name: v })}
              onSubmit={() => { setPresets(renamePreset(presets, edit.i, edit.name)); setEdit(null); }} />
            <View style={{ flexDirection: 'row', gap: 10, justifyContent: 'flex-end' }}>
              <SBtn kind="ghost" icon="trash" label={t('삭제')} onPress={() => { setPresets(removePreset(presets, edit.i)); setEdit(null); }} />
              <SBtn kind="ghost" icon="x" label={t('취소')} onPress={() => setEdit(null)} />
              <SBtn kind="primary" icon="save" label={t('저장')} onPress={() => { setPresets(renamePreset(presets, edit.i, edit.name)); setEdit(null); }} />
            </View>
          </View>
        </Modal>
      )}
    </>
  );
}

const styles = StyleSheet.create({
  wrap: { position: 'absolute', left: 0, right: 0, alignItems: 'center', zIndex: 20 },
  barBg: { backgroundColor: 'rgba(10,12,16,0.55)', borderWidth: 1, borderColor: 'rgba(255,255,255,0.16)' },
  bar: { height: BAR_H, flexDirection: 'row', alignItems: 'center', gap: 6, paddingLeft: 8, paddingRight: 2 },
  inline: { flexDirection: 'row', alignItems: 'center', gap: 6 },
  sep: { width: 1, height: 24, backgroundColor: 'rgba(255,255,255,0.22)' },
  pill: { width: PILL_W, height: 30, borderRadius: 15, alignItems: 'center', justifyContent: 'center' },
  pillOn: { backgroundColor: '#fff' },
  pillTxt: { color: 'rgba(255,255,255,0.85)', fontSize: 12.5, fontWeight: '800' },
  zoomVal: { color: '#fff', fontSize: 12.5, fontWeight: '800', minWidth: 34, textAlign: 'center' },
  rulerVal: { position: 'absolute', top: -26, alignSelf: 'center', backgroundColor: '#fff', borderRadius: 9, paddingHorizontal: 7, paddingVertical: 1 },
  rulerValTxt: { color: '#111', fontSize: 13, fontWeight: '900' },
  rulerEnd: { position: 'absolute', top: 6, color: '#fff', fontSize: 14, fontWeight: '900' },
  round: { height: 32, borderRadius: 16, borderWidth: 1, paddingHorizontal: 8, alignItems: 'center', justifyContent: 'center' },
  roundTxt: { color: '#fff', fontSize: 12, fontWeight: '800' },
  iconBtn: { width: 28, height: 32, alignItems: 'center', justifyContent: 'center' },
  grip: { width: 28, height: 40, alignItems: 'center', justifyContent: 'center' },
  chipsWrap: { position: 'absolute', alignItems: 'center', width: 600 },
  chips: { alignItems: 'center', gap: 6 },
  chip: { flexDirection: 'row', alignItems: 'center', gap: 6, paddingHorizontal: 12, paddingVertical: 5, borderRadius: 14, maxWidth: 560 },
  chipTxt: { color: '#fff', fontSize: 12, fontWeight: '700' },
  pop: { position: 'absolute', backgroundColor: 'rgba(10,12,16,0.78)', borderWidth: 1, borderColor: 'rgba(255,255,255,0.16)', padding: 8 },
  popRow: { flexDirection: 'row', alignItems: 'center', gap: 6 },
  popLab: { color: 'rgba(255,255,255,0.8)', fontSize: 11.5, fontWeight: '700' },
  edit: { width: 320, padding: 18, borderWidth: 1 },
});

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { View, Text, StyleSheet, Pressable, PanResponder, ScrollView, Vibration, useWindowDimensions } from 'react-native';
import Animated, { useAnimatedStyle, useSharedValue } from 'react-native-reanimated';
import { Gesture, GestureDetector } from 'react-native-gesture-handler';
import Svg, { Circle, Line, Path, Rect } from 'react-native-svg';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { PtzVideoLayer } from '@/components/control/PtzVideoLayer';
import { PtzMixLayer } from '@/components/control/PtzMixLayer';
import { ThermalButtons, ThermalLayer, ThermalPop, addThermalRoi, isThermalPop, useThermalSettingsLoad, type ThermalDraw, type ThermalPopKind } from '@/components/control/ThermalControls';
import { useDerivedSpeed } from '@/components/SpeedHud';
import { LEFT_X, LEFT_W } from '@/components/control/LeftPanel';
import { RIGHT_X, RIGHT_W } from '@/components/control/RightPanel';
import { Slider, Toggle } from '@/components/ui/controls';
import { ptz } from '@/lib/vision';
import { useViewport, bottomUsed } from '@/store/viewport';
import { useDockView } from '@/store/dockView';
import { useInputMode } from '@/store/inputMode';
import { touchJoyLayout } from '@/lib/touchJoyLayout';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { t } from '@/lib/i18n';
import { isPcEnvironment } from '@/lib/keyboard/mode';
import { useSettings } from '@/store/settings';
import { warnBeep } from '@/components/SignalStrength';
import { useDeviceToggles } from '@/store/deviceToggles';
import { useHasPtz } from '@/store/capability';
import { profileName, useProfiles, useRobots } from '@/store/robots';
import { usePtzQcBusyWatch } from '@/store/ptzQc';
import { usePtzStatePoll, usePtzView } from '@/store/ptzState';
import { ptzPad, usePtzPad } from '@/store/ptzPad';
import { Modal } from '@/components/ui/overlays';
import { EditField, SBtn } from '@/components/panels/settings/common';
import {
  ptzStatusLine, zoomText, addPreset, renamePreset, removePreset, movePreset, presetSummary, focusResendDue, boxBounds, barRange, clampBar, sideDockUp, type BarRange, type SideBlock, MAX_PRESETS, type PtzPreset,
  osdTitle, shownToggle, backlightOn, defogOn, wbIndex, autoFocusOn, detectOn, eventChips, type DetectKey, type EventKey, TOGGLE_PENDING_MS, MAX_MASKS, maskLabel,
} from '@/lib/ptzPanel';
import { ZOOMS, fineCurve, pinchSpeed, pinchStep, rulerSpeed, stepAt, panToMapDeg, boxZoomStep } from '@/lib/ptzGesture';
import { PATROL_DWELLS, patrolStart, patrolStep } from '@/lib/ptzPatrol';
import { media, soundPath } from '@/lib/media';
import { useRobot } from '@/store/robot';
import { SOUNDS, type BundledSound } from '@/lib/sounds';
import { rest } from '@/lib/rest';

export const PTZ_SOURCE_KEYS = ['cctv', 'thermal', 'ptzmix'] as const;
export const isPtzSourceKey = (k: string) => (PTZ_SOURCE_KEYS as readonly string[]).includes(k);

const TOP_MIN = 56;
const POP_DOCK_CLEAR = 120;
const BOTTOM_DOCK = 80;
const EDGE = 8;
const BAR_H = 48;
const PILL_W = 38;
const ZOOM_HOLD_SPEED = 2;
const WHEEL_MS = 250;
const LONG_MS = 300;
const PAN_LIMIT_DEG = 170;
const TILT_UP_DEG = 90;
const TILT_DOWN_DEG = 23;
const BOX_ZOOM_DELAY_MS = 1200;
const PATROL_TICK_MS = 250;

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

const WB_LABELS = ['자동', '실내', '실외'] as const;
const ALARM_CHOICES: (BundledSound | null)[] = [null, ...SOUNDS.filter((s) => s.category === 'alert' || s.id === 'beep')];
const DETECT_ROWS: [DetectKey, string][] = [['motion', '움직임 감지'], ['face', '얼굴 감지'], ['faceMark', '얼굴 표시'], ['tamper', '카메라 가림 감지'], ['defocus', '초점 흐림 감지']];
const EVENT_LABEL: Record<EventKey, string> = { motion: '움직임', face: '얼굴', tamper: '카메라 가림', defocus: '초점 흐림', audio: '소리', fog: '안개' };

function RoundBtn({ label, a11y, on, onPress, onLongPress, onPressIn, onPressOut, w = 34 }: {
  label: string; a11y?: string; on?: boolean; w?: number;
  onPress?: () => void; onLongPress?: () => void; onPressIn?: () => void; onPressOut?: () => void;
}) {
  const { c } = useTheme();
  return (
    <Pressable onPress={onPress} onLongPress={onLongPress ?? (onPressOut ? () => {} : undefined)} onPressIn={onPressIn} onPressOut={onPressOut} delayLongPress={LONG_MS}
      accessibilityRole="button" accessibilityLabel={a11y ?? label} hitSlop={4}
      style={({ pressed }) => [styles.round, { opacity: onPress || onLongPress || onPressIn ? 1 : 0.35, minWidth: w, borderColor: on ? c.accent : 'rgba(255,255,255,0.3)',
        backgroundColor: on ? 'rgba(77,156,245,0.3)' : pressed ? 'rgba(255,255,255,0.2)' : 'transparent' }]}>
      <Text numberOfLines={1} style={styles.roundTxt}>{label}</Text>
    </Pressable>
  );
}

export function PtzOverlay({ sideVoid, bottomVoid }: { sideVoid: number; bottomVoid: number }) {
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
  const isThermal = vpKey === 'thermal';
  const aimAvail = vpKey === 'cctv';
  const viewMode = useViewport((s) => s.viewMode);
  const hasPtz = useHasPtz();
  const ptzView = usePtzView();
  const supported = ptzView.supported === true;
  const dockOpen = useDockView((s) => s.open);
  const shown = isPtzSourceKey(vpKey) && (hasPtz || supported) && !viewMode && !dockOpen;
  const qcBusy = usePtzQcBusyWatch(shown);
  usePtzStatePoll(shown);
  useThermalSettingsLoad(shown && (isThermal || isMix));
  const st = ptzView.state;
  const gone = supported && (ptzView.gone || st?.online === false);
  const locked = qcBusy || gone;
  const presets = useDeviceToggles((s) => s.ptzPresets);
  const [edit, setEdit] = useState<{ i: number; name: string } | null>(null);
  const [delAsk, setDelAsk] = useState<number | null>(null);
  useEffect(() => { if (delAsk == null) return; const id = setTimeout(() => setDelAsk(null), 3000); return () => clearTimeout(id); }, [delAsk]);
  const folded = useSettings((s) => !!s.panelCollapsed.ptzBar);
  const reticleOn = useSettings((s) => !s.panelCollapsed.ptzReticleOff);
  const setFolded = (v: boolean) => { if (v !== folded) useSettings.getState().togglePanelCollapsed('ptzBar'); };
  const [pop, setPop] = useState<null | 'focus' | 'presets' | 'cam' | ThermalPopKind>(null);
  const [dzWant, setDzWant] = useState<{ v: boolean; at: number } | null>(null);
  const [osdWant, setOsdWant] = useState<{ v: boolean; at: number } | null>(null);
  const [blWant, setBlWant] = useState<{ v: boolean; at: number } | null>(null);
  const [fogWant, setFogWant] = useState<{ v: boolean; at: number } | null>(null);
  const [wbWant, setWbWant] = useState<{ v: number; at: number } | null>(null);
  const [afWant, setAfWant] = useState<{ v: boolean; at: number } | null>(null);
  const [detWant, setDetWant] = useState<Partial<Record<DetectKey, { v: boolean; at: number }>>>({});
  const lastManual = useRef(0);
  const robotSpeed = useDerivedSpeed();
  const [popW, setPopW] = useState(0);
  const [popAt, setPopAt] = useState<number | null>(null);
  const [lensAsk, setLensAsk] = useState(false);
  useEffect(() => { if (pop !== 'cam') { setLensAsk(false); setAlarmPick(null); } }, [pop]);
  const [camTab, setCamTab] = useState<'view' | 'detect' | 'mask'>('view');
  const [photoWant, setPhotoWant] = useState<{ v: boolean; at: number } | null>(null);
  const [alarmWant, setAlarmWant] = useState<{ v: boolean; at: number } | null>(null);
  const [recWant, setRecWant] = useState<{ v: boolean; at: number } | null>(null);
  const [alarmPick, setAlarmPick] = useState<string | null>(null);
  const [alarmBusy, setAlarmBusy] = useState(false);
  const [draw, setDraw] = useState<null | 'mask' | 'track' | 'color' | ThermalDraw>(null);
  const trackLostSince = useRef(0);
  const maskDraw = draw === 'mask';
  const setMaskDraw = (v: boolean) => setDraw(v ? 'mask' : null);
  const [maskDel, setMaskDel] = useState<number | null>(null);
  useEffect(() => { if (maskDel == null) return; const id = setTimeout(() => setMaskDel(null), 3000); return () => clearTimeout(id); }, [maskDel]);
  const thermalDraw = draw === 'spot' || draw === 'roi';
  useEffect(() => { if (pop || locked || folded || !shown || (thermalDraw ? !isThermal : !aimAvail)) setDraw(null); }, [pop, locked, folded, aimAvail, shown, isThermal, thermalDraw]);
  const curSerial = useRobots((s) => s.currentSerial);
  const profiles = useProfiles();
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

  const [patrolOn, setPatrolOn] = useState(false);
  const [patrolAt, setPatrolAt] = useState(0);
  const patrolOnRef = useRef(false);
  patrolOnRef.current = patrolOn;
  const boxTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const manual = useCallback(() => {
    lastManual.current = Date.now();
    if (boxTimer.current) { clearTimeout(boxTimer.current); boxTimer.current = null; }
    if (patrolOnRef.current) { patrolOnRef.current = false; setPatrolOn(false); }
  }, []);
  useEffect(() => () => { if (boxTimer.current) clearTimeout(boxTimer.current); }, []);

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
    manual();
    const i = Math.max(0, Math.min(ZOOMS.length - 1, idx));
    setPicked({ i, at: Date.now() });
    useDeviceToggles.setState({ ptzZoom: ZOOMS[i] });
    sent(ptz.zoomX(ZOOMS[i]));
  }, [sent, manual]);
  useEffect(() => {
    if (!locked && shown) return;
    axes.current = { x: 0, y: 0 }; zoomVel.current = 0; wheel.current.until = 0; focusStop(); setRuler(false); setPop(null);
  }, [locked, shown]); // eslint-disable-line react-hooks/exhaustive-deps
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
      if (moving) manual();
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
  }, [shown, sens, sent, supported, pickZoom, manual]);

  const presetsRef = useRef(presets);
  presetsRef.current = presets;
  const stRef = useRef(st);
  stRef.current = st;
  const dwell = useDeviceToggles((s) => s.ptzPatrolDwell);
  const dwellRef = useRef(dwell);
  dwellRef.current = dwell;
  useEffect(() => {
    if (!patrolOn) return;
    const go = (i: number) => {
      const p = presetsRef.current[i];
      if (p) sent(ptz.goTo(p.pan, p.tilt, p.zoom));
      setPatrolAt(i);
    };
    let run = patrolStart(Date.now());
    go(run.i);
    const id = setInterval(() => {
      const r = patrolStep(run, presetsRef.current, stRef.current, Date.now(), dwellRef.current);
      if (!r) { patrolOnRef.current = false; setPatrolOn(false); return; }
      run = r.run;
      if (r.go) go(run.i);
    }, PATROL_TICK_MS);
    return () => clearInterval(id);
  }, [patrolOn, sent]);
  useEffect(() => { if (!shown || locked || !supported) manual(); }, [shown, locked, supported, manual]);

  useEffect(() => {
    if (!isMix && faceTemp) { setFaceTemp(false); ptz.faceTemp(false); }
  }, [isMix]); // eslint-disable-line react-hooks/exhaustive-deps

  const win = useWindowDimensions();
  const insets = useSafeAreaInsets();
  const low = win.height < 500;
  const centerUsed = useViewport((s) => bottomUsed(s.bottomUse));
  const dx = useSharedValue(0);
  const dy = useSharedValue(0);
  const start = useSharedValue({ x: 0, y: 0 });
  const bounds = useSharedValue<BarRange>({ minX: -1e4, maxX: 1e4, minY: -1e4, maxY: 1e4, blocks: [] });
  const [size, setSize] = useState({ w: 400, h: BAR_H });
  const sideDock = useViewport((s) => s.sideDock);
  const sideUp = sideDockUp(win.width, size.w, [sideDock.left, sideDock.right]);
  const top = low ? TOP_MIN + 2 : win.height - Math.max(BOTTOM_DOCK + insets.bottom + 14, centerUsed + 10, sideUp + 10, bottomVoid + EDGE) - BAR_H;
  const wrapRef = useRef<View>(null);
  const sizeW = useRef(size.w);
  sizeW.current = size.w;
  const [origin, setOrigin] = useState<{ x: number; y: number } | null>(null);
  const [openUp, setOpenUp] = useState(!low);
  const measureOrigin = useCallback(() => {
    wrapRef.current?.measureInWindow((wx, y, ww) => {
      const x = wx + (ww - sizeW.current) / 2;
      setOrigin((o) => (o && Math.abs(o.x - x) < 1 && Math.abs(o.y - y) < 1 ? o : { x, y }));
    });
  }, []);
  useEffect(() => { measureOrigin(); }, [win.width, win.height, top, folded, size.w, measureOrigin]);
  const sideCard = useViewport((s) => s.sideCard);
  const touchJoy = useInputMode() === 'touch';
  const range = useMemo(() => {
    if (!origin) return null;
    const joy = touchJoyLayout(win.width, win.height, low);
    const blocks: SideBlock[] = [];
    for (const side of ['left', 'right'] as const) {
      const card = sideCard[side];
      if (card) blocks.push({ side, ...card });
      if (touchJoy) blocks.push({ side, edge: joy.inset + joy.size, top: win.height - joy.bottom - joy.size, bottom: win.height });
    }
    const b = boxBounds(win.width - 2 * sideVoid, win.height - bottomVoid, origin.x - sideVoid, origin.y, size.w, size.h, EDGE, TOP_MIN);
    return barRange(b, win.width, win.height, origin.x, origin.y, size.w, size.h, EDGE, Math.max(centerUsed, sideDock.left.up, sideDock.right.up), blocks);
  }, [win.width, win.height, low, sideVoid, bottomVoid, origin, size.w, size.h, sideCard, touchJoy, centerUsed, sideDock]);
  useEffect(() => { if (range) bounds.value = range; }, [range]); // eslint-disable-line react-hooks/exhaustive-deps
  const drag = Gesture.Pan()
    .runOnJS(true)
    .onStart(() => { start.value = clampBar(bounds.value, dx.value, dy.value); })
    .onUpdate((e) => {
      const p = clampBar(bounds.value, start.value.x + e.translationX, start.value.y + e.translationY);
      dx.value = p.x;
      dy.value = p.y;
    })
    .onEnd(() => {
      if (origin) setOpenUp(origin.y + dy.value > win.height / 2);
      useSettings.getState().setPtzBarPos({ x: dx.value, y: dy.value });
    });
  const barStyle = useAnimatedStyle(() => {
    const p = clampBar(bounds.value, dx.value, dy.value);
    return { transform: [{ translateX: p.x }, { translateY: p.y }] };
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

  const robotMoving = robotSpeed.live && (robotSpeed.speed > 0.05 || Math.abs(robotSpeed.yawRate) > 3);
  const evts: EventKey[] = shown && supported ? eventChips(st?.events ?? null, patrolOn || robotMoving || Date.now() - lastManual.current < 3000) : [];
  const evtBeep = useSettings((s) => s.ptzEventBeep);
  const evtKey = evts.join();
  const prevEvt = useRef('');
  useEffect(() => {
    const before = prevEvt.current.split(',');
    prevEvt.current = evtKey;
    if (evtBeep && evtKey.split(',').some((k) => k && !before.includes(k))) { warnBeep(1320); Vibration.vibrate(200); }
  }, [evtKey, evtBeep]);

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
  const recall = (p: PtzPreset) => { manual(); sent(ptz.goTo(p.pan, p.tilt, p.zoom)); };
  const center = () => { manual(); sent(ptz.returnCenter()); setZi(0); setPop(null); };
  const autoFocus = () => { manual(); sent(ptz.focus(3)); };
  const focusHoldBtn = (label: string, a11y: string, mode: 1 | 2) => (
    <RoundBtn label={label} a11y={a11y} w={44}
      onPressIn={() => {
        manual();
        if (afOn) setAfWant({ v: false, at: Date.now() });
        focusHold.current = { mode, at: Date.now() }; sent(ptz.focus(mode));
      }} onPressOut={focusStop} />
  );
  const boxZoom = (nx: number, ny: number, ratio: number) => {
    manual();
    sent(ptz.aimAt(nx, ny));
    const step = boxZoomStep(rz ?? ZOOMS[zi], ratio);
    if (step == null) return;
    boxTimer.current = setTimeout(() => { boxTimer.current = null; pickZoom(ZOOMS.indexOf(step)); }, BOX_ZOOM_DELAY_MS);
  };
  const patrolName = presets[patrolAt]?.name ?? '';
  const prof = profiles.find((p) => p.serial === curSerial);
  const osdText = osdTitle(prof ? profileName(prof) : '');
  const now = Date.now();
  const dzOn = shownToggle(st?.digitalZoom ?? null, dzWant, now);
  const osdOn = shownToggle(st?.osd ?? null, osdWant, now);
  const blOn = shownToggle(backlightOn(st?.backlight ?? null), blWant, now);
  const fogOn = shownToggle(defogOn(st?.defog ?? null), fogWant, now);
  const detOn = (k: DetectKey) => shownToggle(detectOn(st?.detect ?? null, k), detWant[k] ?? null, now);
  const tracking = st?.track?.status === 1;
  if (st?.track?.status === 2) { if (!trackLostSince.current) trackLostSince.current = now; } else trackLostSince.current = 0;
  const trackLost = trackLostSince.current > 0 && now - trackLostSince.current < 5000;
  const photoOn = shownToggle(st?.eventActions == null ? null : (st.eventActions & 1) !== 0, photoWant, now);
  const alarmOn = shownToggle(st?.eventActions == null ? null : (st.eventActions & 2) !== 0, alarmWant, now);
  const recOn = shownToggle(st?.eventActions == null ? null : (st.eventActions & 4) !== 0, recWant, now);
  const pickAlarm = async (s: BundledSound | null) => {
    setAlarmBusy(true);
    try {
      const path = s ? await media.ensureSound(s) : '';
      setAlarmPick(path);
      await rest.ptzAlarmSound(useRobot.getState().ip, path);
    } catch { sent(false); } finally { setAlarmBusy(false); }
  };
  const camTabs: ['view' | 'detect' | 'mask', string][] = [['view', '화면']];
  if (supported && st?.detect != null) camTabs.push(['detect', '감지 알림']);
  if (supported && st?.masks != null) camTabs.push(['mask', '가림 영역']);
  const tab = camTabs.some(([k]) => k === camTab) ? camTab : 'view';
  const afOn = supported && st?.focusMode != null ? shownToggle(autoFocusOn(st.focusMode), afWant, now) : null;
  const setAutoFocus = (v: boolean) => { setAfWant({ v, at: Date.now() }); sent(ptz.image({ autoFocus: v })); };
  const wbAt = wbWant && now - wbWant.at < TOGGLE_PENDING_MS ? wbWant.v : wbIndex(st?.whiteBalance ?? null);
  const camInfo = [st?.model, st?.firmware].filter(Boolean).join(' · ');
  const hintText = aimAvail
    ? (pc ? t('끌기 = 팬·틸트 · 휠 = 줌 · 클릭 = 그 자리 조준 · 길게 눌러 끌기 = 상자로 확대')
      : t('끌기 = 팬·틸트 · 두 손가락 = 줌 · 탭 = 그 자리 조준 · 길게 눌러 끌기 = 상자로 확대'))
    : isThermal ? t('끌기 = 팬·틸트')
    : (pc ? t('끌기 = 팬·틸트 · 휠 = 줌') : t('끌기 = 팬·틸트 · 두 손가락 = 줌'));

  const chips = (
    <View pointerEvents="none" style={styles.chips}>
      {evts.length > 0 && !locked && (
        <View style={[styles.chip, { backgroundColor: 'rgba(210,80,40,0.88)' }]}>
          <Icon name="warn" size={13} color="#fff" />
          <Text style={styles.chipTxt}>{`${t('감지')}: ${evts.map((k) => t(EVENT_LABEL[k])).join(' · ')}`}</Text>
        </View>
      )}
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
      {patrolOn && !locked && (
        <View style={[styles.chip, { backgroundColor: 'rgba(77,156,245,0.85)' }]}>
          <Icon name="patrol" size={13} color="#fff" />
          <Text style={styles.chipTxt}>{t('순찰 중 {i}/{n} · {name}').replace('{i}', String(patrolAt + 1))
            .replace('{n}', String(presets.length)).replace('{name}', patrolName)}</Text>
        </View>
      )}
      {draw && !locked && (
        <View style={[styles.chip, { backgroundColor: 'rgba(77,156,245,0.85)' }]}>
          <Text style={styles.chipTxt}>{draw === 'mask' ? t('가릴 곳을 끌어 네모를 그리세요 · 짧게 누르면 취소')
            : draw === 'spot' ? t('잴 곳을 탭하세요')
            : draw === 'roi' ? t('잴 곳을 끌어 네모를 그리세요 · 짧게 누르면 취소')
            : t('따라갈 것을 끌어 네모를 그리세요 · 짧게 누르면 취소')}</Text>
        </View>
      )}
      {tracking && !locked && !draw && (
        <View style={[styles.chip, { backgroundColor: 'rgba(77,156,245,0.85)' }]}>
          <Icon name="ptz" size={13} color="#fff" />
          <Text style={styles.chipTxt}>{t('따라가는 중 — 손으로 움직이거나 ◎ 를 누르면 멈춤')}</Text>
        </View>
      )}
      {trackLost && !locked && !draw && (
        <View style={[styles.chip, { backgroundColor: 'rgba(0,0,0,0.6)' }]}>
          <Text style={[styles.chipTxt, { color: c.amberTx }]}>{t('따라가던 것을 놓쳤습니다 — 다시 그려 주세요')}</Text>
        </View>
      )}
      {hint && !locked && !padOn && !line && !folded && !draw && (
        <View style={[styles.chip, { backgroundColor: 'rgba(0,0,0,0.5)' }]}>
          <Text style={styles.chipTxt}>{hintText}</Text>
        </View>
      )}
    </View>
  );

  const barAt = range ? clampBar(range, dx.value, dy.value) : { x: dx.value, y: dy.value };
  const barY = origin ? origin.y + barAt.y : top;
  const barX = origin ? origin.x + barAt.x : (win.width - size.w) / 2;
  const popMid = barX + (size.w - popW) / 2;
  const popWant = isThermal && popAt != null ? popAt - popW / 2 : popMid;
  const popLo = LEFT_X + LEFT_W + 8;
  const popHi = Math.max(popLo, win.width - RIGHT_X - RIGHT_W - 8 - popW);
  const popShift = popW > 0 ? Math.min(Math.max(popWant, popLo), popHi) - popMid : 0;
  const popMax = Math.max(120, openUp ? barY - 8 - TOP_MIN - 16 : win.height - Math.max(POP_DOCK_CLEAR + insets.bottom, bottomVoid + EDGE) - (barY + size.h + 8));
  const popover = pop && !locked && (
    <View onLayout={(e) => setPopW(e.nativeEvent.layout.width)}
      style={[styles.pop, openUp ? { bottom: size.h + 8 } : { top: size.h + 8 }, { borderRadius: radius.md, transform: [{ translateX: popShift }] }]}>
      <ScrollView style={{ maxHeight: popMax }} nestedScrollEnabled showsVerticalScrollIndicator>
      {isThermalPop(pop) && (
        <ThermalPop kind={pop} onDraw={(k) => { setPop(null); setDraw(k); }} onPresets={() => setPop('presets')} />
      )}
      {pop === 'focus' && (
        <View style={styles.popRow}>
          <Text style={styles.popLab}>{t('초점')}</Text>
          {focusHoldBtn(t('근'), t('초점 가까이'), 1)}
          {focusHoldBtn(t('원'), t('초점 멀리'), 2)}
          {afOn == null
            ? <RoundBtn label={t('자동')} a11y={t('자동 초점')} w={44} onPress={autoFocus} />
            : (
              <>
                <Text style={[styles.popLab, { marginLeft: 6 }]}>{t('자동 초점')}</Text>
                <Toggle value={afOn} accessibilityLabel={t('자동 초점')} onChange={setAutoFocus} />
              </>
            )}
        </View>
      )}
      {pop === 'presets' && (
        <View style={{ width: 330, gap: 6 }}>
          <View style={styles.popRow}>
            <Text style={[styles.popTitle, { flex: 1 }]}>{t('PTZ 프리셋')}</Text>
            <Text style={styles.popLab}>{`${presets.length}/${MAX_PRESETS}`}</Text>
          </View>
          {presets.length === 0 && <Text style={styles.popLab}>{t('아직 저장한 위치가 없습니다')}</Text>}
          {presets.map((p, i) => {
            const here = patrolOn && patrolAt === i;
            const asking = delAsk === i;
            return (
              <View key={`${i}:${p.name}`} style={[styles.presetRow, here && { backgroundColor: 'rgba(77,156,245,0.35)' }]}>
                <Text style={styles.presetNo}>{i + 1}</Text>
                <Pressable style={{ flex: 1 }} onPress={() => recall(p)} onLongPress={() => setEdit({ i, name: p.name })} delayLongPress={LONG_MS}
                  accessibilityRole="button" accessibilityLabel={t('프리셋 {n}').replace('{n}', p.name)}>
                  <Text style={styles.roundTxt} numberOfLines={1}>{p.name}</Text>
                  <Text style={styles.presetSub} numberOfLines={1}>{presetSummary(p)}</Text>
                </Pressable>
                <RoundBtn label="▲" a11y={t('위로')} onPress={i > 0 ? () => setPresets(movePreset(presets, i, -1)) : undefined} />
                <RoundBtn label="▼" a11y={t('아래로')} onPress={i < presets.length - 1 ? () => setPresets(movePreset(presets, i, 1)) : undefined} />
                <RoundBtn label={asking ? t('삭제') : '✕'} a11y={asking ? t('지울까요?') : t('삭제')} on={asking} w={asking ? 50 : 34}
                  onPress={() => { if (asking) { setPresets(removePreset(presets, i)); setDelAsk(null); } else setDelAsk(i); }} />
              </View>
            );
          })}
          {presets.length < MAX_PRESETS && (
            <View style={styles.popRow}>
              <RoundBtn label={t('+ 현재 위치 저장')} onPress={canSave ? savePreset : undefined} />
            </View>
          )}
          {presets.length >= 2 && (
            <View style={styles.popRow}>
              <RoundBtn label={patrolOn ? `■ ${t('멈춤')}` : `▶ ${t('순찰 시작')}`} a11y={t('프리셋 순찰')} on={patrolOn} w={88}
                onPress={() => { if (patrolOn) manual(); else { setPatrolOn(true); setPop(null); } }} />
              <View style={styles.sep} />
              <Text style={styles.popLab}>{t('머무는 시간')}</Text>
              {PATROL_DWELLS.map((d) => (
                <RoundBtn key={d} label={t('{s}초').replace('{s}', String(d))} w={44} on={dwell === d}
                  onPress={() => useDeviceToggles.setState({ ptzPatrolDwell: d })} />
              ))}
            </View>
          )}
        </View>
      )}
      {pop === 'cam' && (
        <View style={{ width: 280, gap: 8 }}>
          <Text style={styles.popTitle}>{t('카메라 설정')}</Text>
          {camTabs.length > 1 && (
            <View style={[styles.popRow, { flexWrap: 'wrap' }]}>
              {camTabs.map(([k, l]) => <RoundBtn key={k} label={t(l)} w={58} on={tab === k} onPress={() => setCamTab(k)} />)}
            </View>
          )}
          {tab === 'view' && (
            <>
              <View style={styles.popRow}>
                <Text style={styles.popLab}>{t('감도')}</Text>
                <View style={{ flex: 1 }}>
                  <Slider width="100%" value={sens * 100} onChange={(v) => setSens(Math.max(10, v) / 100)} />
                </View>
                <Text style={[styles.popLab, { width: 36, textAlign: 'right' }]}>{`${Math.round(sens * 100)}%`}</Text>
              </View>
              {aimAvail && (
                <View style={styles.popRow}>
                  <Text style={[styles.popLab, { flex: 1 }]}>{t('가운데 표시')}</Text>
                  <Toggle value={reticleOn} accessibilityLabel={t('가운데 표시')} onChange={() => useSettings.getState().togglePanelCollapsed('ptzReticleOff')} />
                </View>
              )}
              {supported && st?.settings && (
                <>
                <View style={styles.popRow}>
                  <Text style={[styles.popLab, { flex: 1 }]}>{t('디지털 줌 확장')}</Text>
                  <Toggle value={dzOn ?? false} accessibilityLabel={t('디지털 줌 확장')}
                    onChange={(v) => { setDzWant({ v, at: Date.now() }); sent(ptz.digitalZoom(v)); }} />
                </View>
                <View style={styles.popRow}>
                  <View style={{ flex: 1 }}>
                    <Text style={styles.popLab}>{t('화면 글자')}</Text>
                    <Text style={styles.popSub} numberOfLines={1}>{t('{name} · 날짜·시간').replace('{name}', osdText)}</Text>
                  </View>
                  <Toggle value={osdOn ?? false} accessibilityLabel={t('화면 글자')}
                    onChange={(v) => { setOsdWant({ v, at: Date.now() }); sent(ptz.osd(v, osdText)); }} />
                </View>
                {st.image && (
                  <>
                    <View style={styles.popRow}>
                      <Text style={[styles.popLab, { flex: 1 }]}>{t('역광 보정')}</Text>
                      <Toggle value={blOn ?? false} accessibilityLabel={t('역광 보정')}
                        onChange={(v) => { setBlWant({ v, at: Date.now() }); sent(ptz.image({ backlight: v })); }} />
                    </View>
                    <View style={styles.popRow}>
                      <Text style={[styles.popLab, { flex: 1 }]}>{t('안개 제거')}</Text>
                      <Toggle value={fogOn ?? false} accessibilityLabel={t('안개 제거')}
                        onChange={(v) => { setFogWant({ v, at: Date.now() }); sent(ptz.image({ defog: v })); }} />
                    </View>
                    <View style={styles.popRow}>
                      <Text style={[styles.popLab, { flex: 1 }]}>{t('화이트밸런스')}</Text>
                      {WB_LABELS.map((l, i) => (
                        <RoundBtn key={l} label={t(l)} a11y={`${t('화이트밸런스')} ${t(l)}`} w={44} on={wbAt === i}
                          onPress={() => { setWbWant({ v: i, at: Date.now() }); sent(ptz.image({ wb: i })); }} />
                      ))}
                    </View>
                  </>
                )}
                {!!camInfo && <Text style={styles.popSub} numberOfLines={1}>{camInfo}</Text>}
                {lensAsk ? (
                  <View style={styles.popRow}>
                    <Text style={[styles.popSub, { flex: 1 }]}>{t('초점을 새로 잡습니다 — 몇 초 동안 영상이 흐릴 수 있습니다')}</Text>
                    <RoundBtn label={t('취소')} onPress={() => setLensAsk(false)} />
                    <RoundBtn label={t('초기화')} on onPress={() => { manual(); sent(ptz.lensReset()); setLensAsk(false); setPop(null); }} />
                  </View>
                ) : (
                  <RoundBtn label={t('렌즈 초기화')} onPress={() => setLensAsk(true)} />
                )}
                </>
              )}
            </>
          )}
          {tab === 'detect' && st?.detect != null && (
            <>
              {DETECT_ROWS.filter(([k]) => k !== 'faceMark' || detOn('face')).map(([k, label]) => (
                <View key={k} style={styles.popRow}>
                  <Text style={[styles.popLab, { flex: 1 }]}>{t(label)}</Text>
                  <Toggle value={detOn(k) ?? false} accessibilityLabel={t(label)}
                    onChange={(v) => { setDetWant((w) => ({ ...w, [k]: { v, at: Date.now() } })); sent(ptz.image({ detect: { [k]: v } })); }} />
                </View>
              ))}
              <Text style={[styles.popLab, { marginTop: 4 }]}>{t('감지되면')}</Text>
              {st.eventActions != null && (
                <View style={styles.popRow}>
                  <View style={{ flex: 1 }}>
                    <Text style={styles.popLab}>{t('사진 저장')}</Text>
                    <Text style={styles.popSub} numberOfLines={1}>{t('로봇 사진 폴더 · 감지가 시작될 때 한 장')}</Text>
                  </View>
                  <Toggle value={photoOn ?? false} accessibilityLabel={t('사진 저장')}
                    onChange={(v) => { setPhotoWant({ v, at: Date.now() }); sent(ptz.eventActions(((st.eventActions ?? 0) & ~1) | (v ? 1 : 0))); }} />
                </View>
              )}
              <View style={styles.popRow}>
                <View style={{ flex: 1 }}>
                  <Text style={styles.popLab}>{t('조종기 알림')}</Text>
                  <Text style={styles.popSub} numberOfLines={2}>{t('이 기기 · 소리(폰·태블릿 앱은 진동)')}</Text>
                </View>
                <Toggle value={evtBeep} accessibilityLabel={t('조종기 알림')} onChange={(v) => useSettings.getState().setPtzEventBeep(v)} />
              </View>
              {st.eventActions != null && st.alarmSound != null && (
                <View style={styles.popRow}>
                  <View style={{ flex: 1 }}>
                    <Text style={styles.popLab}>{t('영상 녹화')}</Text>
                    <Text style={styles.popSub} numberOfLines={2}>{t('PTZ 화면 20초 · 이어지면 늘림(최대 2분) · 미디어 영상에 PTZ')}</Text>
                  </View>
                  <Toggle value={recOn ?? false} accessibilityLabel={t('영상 녹화')}
                    onChange={(v) => { setRecWant({ v, at: Date.now() }); sent(ptz.eventActions(((st.eventActions ?? 0) & ~4) | (v ? 4 : 0))); }} />
                </View>
              )}
              {st.eventActions != null && st.alarmSound != null && (
                <>
                  <View style={styles.popRow}>
                    <View style={{ flex: 1 }}>
                      <Text style={styles.popLab}>{t('로봇 경고음')}</Text>
                      <Text style={styles.popSub} numberOfLines={2}>{t('현장 스피커로 — 사운드의 스피커 선택(PTZ 카메라·로봇)을 따름')}</Text>
                    </View>
                    <Toggle value={alarmOn ?? false} accessibilityLabel={t('로봇 경고음')}
                      onChange={(v) => { setAlarmWant({ v, at: Date.now() }); sent(ptz.eventActions(((st.eventActions ?? 0) & ~2) | (v ? 2 : 0))); }} />
                  </View>
                  {alarmOn && (
                    <View style={[styles.popRow, { flexWrap: 'wrap' }]}>
                      {ALARM_CHOICES.map((s) => {
                        const path = s ? soundPath(s) : '';
                        return (
                          <RoundBtn key={s?.id ?? 'beep'} label={s ? t(s.label) : t('기본 삐 소리')} on={(alarmPick ?? st.alarmSound) === path}
                            onPress={alarmBusy ? undefined : () => { void pickAlarm(s); }} />
                        );
                      })}
                    </View>
                  )}
                </>
              )}
            </>
          )}
          {tab === 'mask' && st?.masks != null && (
            <>
              <View style={[styles.popRow, { marginTop: 4 }]}>
                <Text style={[styles.popLab, { flex: 1 }]}>{t('가림 영역')}</Text>
                <Text style={styles.popLab}>{`${st.masks.length}/${MAX_MASKS}`}</Text>
              </View>
              <Text style={styles.popSub}>{t('영상의 네모를 회색으로 덮습니다(녹화·사진에도, 둘레를 조금 넓게). 줌을 바꾸면 따라 커지고 작아지지만, 머리를 돌리면 화면 같은 자리에 남습니다')}</Text>
              {st.masks.map((m) => {
                const asking = maskDel === m.n;
                return (
                  <View key={m.n} style={styles.popRow}>
                    <Text style={[styles.popLab, { flex: 1 }]}>{t(maskLabel(m).key).replace('{n}', String(m.n)).replace('{z}', maskLabel(m).z)}</Text>
                    <RoundBtn label={asking ? t('삭제') : '✕'} a11y={asking ? t('지울까요?') : t('삭제')} on={asking} w={asking ? 50 : 34}
                      onPress={() => { if (asking) { sent(ptz.mask({ remove: m.n })); setMaskDel(null); } else setMaskDel(m.n); }} />
                  </View>
                );
              })}
              <View style={styles.popRow}>
                {aimAvail && st.masks.length < MAX_MASKS && (
                  <RoundBtn label={t('+ 화면에 그려 가리기')} onPress={() => { setPop(null); setMaskDraw(true); }} />
                )}
                {st.masks.length >= 2 && (
                  <RoundBtn label={maskDel === 0 ? t('모두 지울까요?') : t('전부 지우기')} on={maskDel === 0}
                    onPress={() => { if (maskDel === 0) { sent(ptz.mask({ remove: 0 })); setMaskDel(null); } else setMaskDel(0); }} />
                )}
              </View>
            </>
          )}
        </View>
      )}
      </ScrollView>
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
        {!isThermal && <Text style={styles.zoomVal}>{zoomLabel}</Text>}
        <Icon name="maximize" size={14} color="#fff" />
      </Pressable>
      {grip}
    </View>
  ) : (
    <View style={styles.bar}>
      <View pointerEvents={locked ? 'none' : 'auto'} style={[styles.inline, { opacity: locked ? 0.35 : 1 }]}>
        <Pressable onPress={center} onLongPress={() => setPop(pop === 'cam' ? null : 'cam')} delayLongPress={LONG_MS}
          accessibilityRole="button" accessibilityLabel={t('PTZ 가운데로(길게 누르면 카메라 설정)')} hitSlop={4}>
          <MiniMap deg={mapDeg} tilt={tiltUpDeg} accent={c.accent} />
        </Pressable>
        <View style={styles.sep} />
        {isThermal ? <ThermalButtons pop={pop} onPop={(k, cx) => { setPop(k); setPopAt(cx ?? null); }} /> : <>
        <View {...zonePan.panHandlers} pointerEvents="box-only" style={{ width: PILL_W * ZOOMS.length, height: 34 }}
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
          <RoundBtn label="AF" a11y={t('초점')} on={pop === 'focus'} onPress={() => setPop(pop === 'focus' ? null : 'focus')} />
        )}
        {supported && (
          <RoundBtn label="★" a11y={t('PTZ 프리셋')} on={pop === 'presets'} onPress={() => setPop(pop === 'presets' ? null : 'presets')} />
        )}
        {supported && aimAvail && st?.track != null && (
          <RoundBtn label="◎" a11y={t('따라가기')} on={tracking || draw === 'track'}
            onPress={() => {
              if (tracking) { sent(ptz.track(null)); return; }
              setPop(null);
              setDraw(draw === 'track' ? null : 'track');
            }} />
        )}
        {supported && aimAvail && st?.trackColor && !tracking && (
          <RoundBtn label="Color" a11y="Color Tracking" on={draw === 'color'} onPress={() => {
            setPop(null);
            setDraw(draw === 'color' ? null : 'color');
          }} />
        )}
        {isMix && (
          <RoundBtn label={`FaceTemp ${faceTemp ? 'ON' : 'OFF'}`} on={faceTemp} w={90}
            onPress={() => { const nv = !faceTemp; setFaceTemp(nv); sent(ptz.faceTemp(nv)); }} />
        )}
        </>}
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
      {isThermal && <ThermalLayer cover={(sideCard.right?.edge ?? 0) - sideVoid} />}
      {isMix && <PtzMixLayer faceTemp={faceTemp} />}
      {!locked && (
        <PtzVideoLayer aim={aimAvail} reticle={reticleOn}
          onStick={(x, y) => { axes.current = { x, y }; }}
          onPinch={(r) => { if (supported && !isThermal) zoomVel.current = pinchSpeed(r); }}
          onPinchEnd={(r) => { if (isThermal) return; if (supported) zoomVel.current = 0; else pickZoom(pinchStep(ziRef.current, r)); }}
          onAim={(nx, ny) => { manual(); sent(ptz.aimAt(nx, ny)); }}
          onBox={boxZoom}
          boxDraw={draw === 'color' ? 'track' : draw}
          onDrawBox={(b) => {
            const kind = draw;
            setDraw(null);
            if (!b) return;
            if (kind === 'mask') sent(ptz.mask({ add: b }));
            else if (kind === 'spot' || kind === 'roi') addThermalRoi(kind, b);
            else if (kind === 'track' || kind === 'color') { manual(); sent(ptz.track(b, kind === 'color')); }
          }}
          trackBox={tracking ? st?.track?.box ?? null : null}
          masks={(pop === 'cam' && tab === 'mask') || maskDraw ? st?.masks : null}
          onWheel={(dir) => {
            if (isThermal) return;
            if (supported) wheel.current = { dir, until: Date.now() + WHEEL_MS };
            else if (Date.now() > wheel.current.until) { wheel.current.until = Date.now() + 350; pickZoom(ziRef.current + dir); }
          }} />
      )}
      {!!pop && !locked && <Pressable style={[StyleSheet.absoluteFill, { zIndex: 19 }]} onPress={() => setPop(null)} accessibilityLabel={t('닫기')} />}
      <View ref={wrapRef} pointerEvents="box-none" style={[styles.wrap, { top }]}>
        <Animated.View onLayout={(e) => {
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
  presetRow: { flexDirection: 'row', alignItems: 'center', gap: 6, paddingVertical: 3, paddingHorizontal: 4, borderRadius: 8 },
  presetNo: { width: 20, color: 'rgba(255,255,255,0.7)', fontSize: 12, fontWeight: '700', textAlign: 'center' },
  presetSub: { color: 'rgba(255,255,255,0.6)', fontSize: 11, marginTop: 1 },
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
  popTitle: { color: '#fff', fontSize: 12.5, fontWeight: '800' },
  popSub: { color: 'rgba(255,255,255,0.6)', fontSize: 11 },
  edit: { width: 320, padding: 18, borderWidth: 1 },
});

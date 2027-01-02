import { useCallback, useEffect, useRef, useState } from 'react';
import { AppState, Platform, StyleSheet, Text, View, useWindowDimensions, type GestureResponderEvent, type LayoutChangeEvent } from 'react-native';
import Svg, { G, Path } from 'react-native-svg';
import { useFocusEffect } from 'expo-router';
import { useTheme } from '@/theme';
import { useRb } from '@/rb/theme';
import { ArmHoldButton } from '@/components/ArmHoldButton';
import { CameraView } from '@/components/CameraView';
import { notify } from '@/components/DoneToast';
import { FrontFootPanel } from '@/components/control/FrontFootPanel';
import { FrontFootRefOverlay } from '@/components/FrontFootRefOverlay';
import { Joystick } from '@/components/Joystick';
import { RobotModel3D } from '@/components/RobotModel3D';
import { SBtn } from '@/components/panels/settings/common';
import { Segmented, Toggle } from '@/components/ui/controls';
import { connection } from '@/lib/connection';
import { basicJogSpeed, frontFootIk, frontFootLeg, jogIndicator, jogStep, JOG_PERIOD_MS, JOG_ARROW_LINGER_MS } from '@/lib/frontFootIk';
import { gait } from '@/lib/gait';
import { t } from '@/lib/i18n';
import { useCompactH } from '@/lib/layout';
import { touchJoyLayout } from '@/lib/touchJoyLayout';
import { resolveTouchAxes } from '@/lib/touchAxes';
import { restErrorText } from '@/lib/errorText';
import { useInputMode, setControlScreenActive } from '@/store/inputMode';
import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import { useTelemetry } from '@/store/telemetry';

const FRONT_STREAM_ID = 1;
const PANEL_MIN_H = 240;
const THUMB = 14;

const BASIC_JOG_PERIOD_MS = 100;
const BASIC_JOG_TAP_MS = 130;
const ZERO_AXES: [number, number, number] = [0, 0, 0];

const refused = (nm: string) => (e: Error) => notify(`${nm} — ${restErrorText(e)}`, 'warn');

type Jog = { id: string; label: string; d: [number, number, number]; glyph: 'arrow' | 'lift'; rot: number };
const FWD: Jog = { id: 'fwd', label: '앞', d: [1, 0, 0], glyph: 'arrow', rot: 0 };
const BACK: Jog = { id: 'back', label: '뒤', d: [-1, 0, 0], glyph: 'arrow', rot: 180 };
const LEFT: Jog = { id: 'left', label: '왼쪽', d: [0, 1, 0], glyph: 'arrow', rot: -90 };
const RIGHT: Jog = { id: 'right', label: '오른쪽', d: [0, -1, 0], glyph: 'arrow', rot: 90 };
const UP: Jog = { id: 'up', label: '위', d: [0, 0, 1], glyph: 'lift', rot: 0 };
const DOWN: Jog = { id: 'down', label: '아래', d: [0, 0, -1], glyph: 'lift', rot: 180 };

function StepSlider({ value, onChange, enabled, precise }: { value: number; onChange: (s: number) => void; enabled: boolean; precise: boolean }) {
  const { c: rb } = useRb();
  const [h, setH] = useState(0);
  const top = useRef(0);
  const pick = (pageY: number) => {
    if (!h) return;
    const y = Math.min(h, Math.max(0, pageY - top.current));
    onChange(Math.round((1 - (2 * y) / h) * 20) / 20);
  };
  const grant = (e: GestureResponderEvent) => {
    top.current = e.nativeEvent.pageY - e.nativeEvent.locationY;
    pick(e.nativeEvent.pageY);
  };
  const ink = enabled ? rb('fg-default') : rb('fg-disabled');
  return (
    <View style={styles.stepCol}>
      <Text style={{ color: ink, fontSize: 11, fontWeight: '600' }}>{precise ? `${(jogStep(value) * 100).toFixed(1)} cm` : `${Math.round(basicJogSpeed(value) * 100)}%`}</Text>
      <View onLayout={(e) => setH(e.nativeEvent.layout.height)} pointerEvents="box-only"
        onStartShouldSetResponder={() => enabled} onMoveShouldSetResponder={() => enabled}
        onResponderGrant={grant} onResponderMove={(e) => pick(e.nativeEvent.pageY)} onResponderTerminationRequest={() => false}
        style={[styles.stepTrack, { borderColor: rb('border-default'), backgroundColor: rb('bg-card') }]}>
        <View style={[styles.stepMid, { backgroundColor: rb('border-default') }]} />
        <View style={[styles.stepThumb, { top: h ? ((1 - value) / 2) * (h - THUMB) : 0, backgroundColor: enabled ? rb('fg-brand') : rb('fg-disabled'), borderColor: rb('fg-static-white') }]} />
      </View>
      <Text style={{ color: rb('fg-subtle'), fontSize: 11 }}>{t('속도')}</Text>
    </View>
  );
}

function Glyph({ kind, rot, color, size }: { kind: Jog['glyph']; rot: number; color: string; size: number }) {
  return (
    <Svg width={size} height={size} viewBox="0 0 24 24">
      <G rotation={rot} origin="12, 12">
        {kind === 'arrow'
          ? <Path d="M12 20V5M5 12l7-7 7 7" stroke={color} strokeWidth={2.4} strokeLinecap="round" strokeLinejoin="round" fill="none" />
          : <Path d="M5 4h14M12 21V9M6.5 14.5L12 9l5.5 5.5" stroke={color} strokeWidth={2.4} strokeLinecap="round" strokeLinejoin="round" fill="none" />}
      </G>
    </Svg>
  );
}

export function FrontFootWorkspace({ onExit }: { onExit: () => void }) {
  const { c, radius } = useTheme();
  const { c: rb } = useRb();
  const connected = useRobot((s) => s.conn === 'connected');
  const gaitId = useRobot((s) => s.robot?.gait_id);
  const ikOn = useTelemetry((s) => !!s.frontFootRef?.active);
  const controlMode = useTelemetry((s) => s.frontFootRef?.controlMode ?? 0);
  const jointOn = controlMode === 4;
  const allowed = useRobot((s) => !s.owner || s.isMine);
  const robotIp = useRobot((s) => s.ip);
  const [jointPending, setJointPending] = useState(false);
  const touch = useInputMode() === 'touch';
  const gpOneStick = useSettings((s) => s.gpOneStick);
  const [focused, setFocused] = useState(false);
  const [held, setHeld] = useState<string | null>(null);
  const [scale, setScaleState] = useState(0);
  const scaleRef = useRef(0);
  const setScale = (s: number) => { scaleRef.current = s; setScaleState(s); };
  const timer = useRef<ReturnType<typeof setInterval> | null>(null);
  const releaseTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const jogRequest = useRef<AbortController | null>(null);
  const activeJog = useRef<string | null>(null);
  const basicJog = useRef<{ started: number; ip: string; gaitId: number | undefined } | null>(null);
  const pad = useRef({ left: { x: 0, y: 0 }, right: { x: 0, y: 0 } });
  const [col, setCol] = useState({ w: 0, h: 0 });
  const { width: winW, height: winH } = useWindowDimensions();
  const joy = touchJoyLayout(winW, winH, useCompactH());

  const leg = frontFootLeg(gaitId);
  const inGait = leg != null;
  const [switching, setSwitching] = useState<'FR' | 'FL' | null>(null);
  const [resumeIk, setResumeIk] = useState(false);
  const [want, setWant] = useState<boolean | null>(null);
  const ikShown = want ?? ((!!switching && resumeIk) || ikOn);
  const canControl = focused && connected && inGait && allowed && !switching && want == null && !jointPending && controlMode !== 2;
  const canJog = canControl && !jointOn && (ikOn || controlMode === 0 || controlMode === 1);
  useEffect(() => { if (jointOn) setJointPending(false); }, [jointOn]);
  useEffect(() => {
    if (!jointPending) return;
    const id = setTimeout(() => setJointPending(false), 3000);
    return () => clearTimeout(id);
  }, [jointPending]);

  const stopJog = useCallback(() => {
    if (!activeJog.current) return;
    activeJog.current = null;
    if (timer.current) clearInterval(timer.current);
    timer.current = null;
    if (releaseTimer.current) clearTimeout(releaseTimer.current);
    releaseTimer.current = null;
    jogRequest.current?.abort();
    jogRequest.current = null;
    const previous = basicJog.current;
    basicJog.current = null;
    const robot = useRobot.getState();
    if (previous && robot.conn === 'connected' && robot.ip === previous.ip && robot.robot?.gait_id === previous.gaitId
      && (!robot.owner || robot.isMine)) {
      const request = new AbortController();
      jogRequest.current = request;
      void gait.frontFootBasicAxes(ZERO_AXES, request.signal).catch((error) => {
        if (!request.signal.aborted) console.warn(error);
      });
    }
    if (jogIndicator.held) { jogIndicator.held = false; jogIndicator.until = Date.now() + JOG_ARROW_LINGER_MS; }
    setHeld(null);
  }, []);
  const releaseJog = (id: string) => {
    if (activeJog.current !== id) return;
    if (timer.current) clearInterval(timer.current);
    timer.current = null;
    const started = basicJog.current?.started;
    const remaining = started == null ? 0 : BASIC_JOG_TAP_MS - (Date.now() - started);
    if (remaining <= 0) { stopJog(); return; }
    if (releaseTimer.current) clearTimeout(releaseTimer.current);
    releaseTimer.current = setTimeout(stopJog, remaining);
    setHeld(null);
  };
  const startJog = (j: Jog) => {
    if (!canJog) return;
    stopJog();
    activeJog.current = j.id;
    if (!ikOn) basicJog.current = { started: Date.now(), ip: robotIp, gaitId };
    const [x, y, z] = j.d;
    const step = () => {
      jogRequest.current?.abort();
      const request = new AbortController();
      jogRequest.current = request;
      if (ikOn) {
        const distance = jogStep(scaleRef.current);
        frontFootIk.move(x * distance, y * distance, z * distance, request.signal);
      } else {
        const speed = basicJogSpeed(scaleRef.current);
        void gait.frontFootBasicAxes([x * speed, z * speed, -y * speed], request.signal).catch((error) => {
          if (!request.signal.aborted) console.warn(error);
        });
      }
    };
    step();
    timer.current = setInterval(step, ikOn ? JOG_PERIOD_MS : BASIC_JOG_PERIOD_MS);
    if (ikOn) {
      jogIndicator.dir = j.d;
      jogIndicator.held = true;
    }
    setHeld(j.id);
  };
  useEffect(() => { stopJog(); }, [canJog, robotIp, gaitId, ikOn, stopJog]);
  useEffect(() => {
    const subscription = AppState.addEventListener('change', (state) => { if (state !== 'active') stopJog(); });
    return () => { subscription.remove(); stopJog(); };
  }, [stopJog]);
  const exiting = focused && gaitId != null && !inGait && !switching;
  useEffect(() => { if (exiting) onExit(); }, [exiting, gaitId, onExit]);
  useEffect(() => {
    if (!switching || leg !== switching) return;
    setSwitching(null);
    setResumeIk(false);
    if (resumeIk && focused && connected && allowed) { setWant(true); frontFootIk.on(); }
  }, [switching, leg, resumeIk, focused, connected, allowed]);
  useEffect(() => {
    if (!switching) return;
    const id = setTimeout(() => { setSwitching(null); setResumeIk(false); }, 30000);
    return () => clearTimeout(id);
  }, [switching]);
  const setIk = (v: boolean, nm: string) => { stopJog(); setWant(v); (v ? frontFootIk.on() : frontFootIk.off()).catch(refused(nm)); };
  useEffect(() => {
    if (want != null && controlMode !== 2 && !jointOn && ikOn === want) setWant(null);
  }, [want, ikOn, jointOn, controlMode]);
  useEffect(() => {
    if (want == null || switching) return;
    const id = setTimeout(() => setWant(null), 3000);
    return () => clearTimeout(id);
  }, [want, switching]);
  const pickLeg = (k: 'FR' | 'FL') => {
    if (k === leg || !canControl || jointOn) return;
    stopJog();
    setResumeIk(ikShown);
    setSwitching(k);
    connection.sendMotion(k === 'FL' ? 'ai_3leg_fl_control' : 'ai_3leg_fr_control');
  };

  useFocusEffect(useCallback(() => {
    setFocused(true);
    setControlScreenActive(true);
    return () => {
      setFocused(false);
      setControlScreenActive(false);
      pad.current = { left: { x: 0, y: 0 }, right: { x: 0, y: 0 } };
      connection.setAxes('L', 0, 0);
      connection.setAxes('R', 0, 0);
      stopJog();
    };
  }, [stopJog]));
  const stick = (side: 'left' | 'right') => (nx: number, ny: number) => {
    pad.current[side] = { x: nx, y: ny };
    const { L, R } = resolveTouchAxes(gpOneStick, pad.current.left, pad.current.right);
    connection.setAxes('L', L.x, L.y);
    connection.setAxes('R', R.x, R.y);
  };

  const onCol = (e: LayoutChangeEvent) => {
    const { width, height } = e.nativeEvent.layout;
    setCol((o) => (o.w === width && o.h === height ? o : { w: width, h: height }));
  };
  const camH = Math.max(0, Math.min((col.w * 9) / 16, col.h - PANEL_MIN_H - 8));
  const camW = Math.min(col.w, (camH * 16) / 9);
  const panelH = Math.max(0, col.h - camH - 8);
  const panelPadL = touch ? joy.inset + joy.size + 12 - 8 : 10;

  const status = !connected ? '연결 확인 필요'
    : switching ? '앞발 바꾸는 중 — AI Walk 를 거쳐 다시 들어옵니다.'
    : !inGait ? '3족 제어 모드로 바뀌는 중'
    : want != null || jointPending || controlMode === 2 ? '앞발 제어 전환 중'
    : jointOn ? '관절 제어 — 버튼으로 관절을 조작합니다.'
    : ikShown ? '정밀 제어 — 버튼으로 앞발 위치를 옮깁니다.'
    : '기본 제어 — 버튼으로 앞발의 앞뒤·높이·롤을 조절합니다.';
  const jog = (j: Jog) => {
    const on = held === j.id;
    const label = !ikShown && j.id === 'left' ? '왼쪽 롤' : !ikShown && j.id === 'right' ? '오른쪽 롤' : j.label;
    const ink = on ? rb('fg-static-white') : canJog ? rb('fg-default') : rb('fg-disabled');
    return (
      <ArmHoldButton key={j.id} label={t(label)} disabled={!canJog} held={on}
        onStart={() => startJog(j)} onEnd={() => releaseJog(j.id)}
        style={[styles.jog, { borderRadius: radius.lg, borderColor: on ? rb('border-brand') : rb('border-default'),
          backgroundColor: on ? rb('fg-brand') : rb('bg-card') }]}>
        <Glyph kind={j.glyph} rot={j.rot} color={ink} size={26} />
        <Text style={{ color: ink, fontSize: 12, fontWeight: '600', marginTop: 2 }}>{t(label)}</Text>
      </ArmHoldButton>
    );
  };

  if (exiting) return null;

  return (
    <View testID="front-foot-workspace" style={styles.root}>
      <View style={styles.cols}>
      <View style={styles.left} onLayout={onCol}>
        <View testID="front-foot-camera" style={[styles.cam, { width: camW, height: camH, borderColor: c.line, borderRadius: radius.lg, backgroundColor: c.bg }]}>
          <CameraView streamId={FRONT_STREAM_ID} active={focused} fit="contain" />
          <FrontFootRefOverlay />
        </View>
        <View testID="front-foot-controls" style={[styles.panel, { height: panelH, paddingLeft: panelPadL, borderColor: rb('border-default'), borderRadius: radius.lg, backgroundColor: rb('bg-raised') }]}>
          <View style={styles.cluster}>
            <View style={styles.toolbar}>
              <View style={styles.switchRow}>
                <Text style={{ color: rb('fg-default'), fontSize: 12, fontWeight: '600' }}>{t('정밀 제어 모드')}</Text>
                <Toggle value={ikShown} disabled={!canControl} onChange={(v) => setIk(v, t('정밀 제어 모드'))} />
                <Text style={{ width: 26, color: ikShown ? rb('fg-success') : rb('fg-subtle'), fontSize: 11, fontWeight: '700' }}>{ikShown ? 'ON' : 'OFF'}</Text>
              </View>
              <View style={{ width: 150 }}>
                <Segmented options={[{ key: 'FL', label: t('왼발') }, { key: 'FR', label: t('오른발') }]}
                  value={switching ?? leg ?? 'FR'} onChange={pickLeg} disabled={!canControl || jointOn} />
              </View>
              <SBtn icon="quadLegLifted" kind={jointOn ? 'primary' : 'ghost'} label={t(jointOn ? '기본 제어로 복귀' : '앞발 관절 제어')}
                disabled={!canControl || controlMode === 0} onPress={() => {
                  if (jointOn) { setIk(false, t('기본 제어로 복귀')); return; }
                  stopJog();
                  setJointPending(true);
                  frontFootIk.joint().catch(refused(t('앞발 관절 제어')));
                }} />
              <Text numberOfLines={2} style={{ flex: 1, color: canJog ? rb('fg-success') : rb('fg-subtle'), fontSize: 12 }}>{t(status)}</Text>
              <SBtn kind="ghost" icon="walk" label={t('3족 모드 종료')} disabled={!connected || !allowed}
                onPress={() => { stopJog(); connection.sendMotion('ai_walk'); }} />
            </View>
            {jointOn ? <FrontFootPanel enabled={canControl} /> : <View style={styles.jogs}>
              <StepSlider value={scale} onChange={setScale} enabled={canJog} precise={ikShown} />
              <View style={styles.cross}>
                <View style={styles.row}><View style={styles.gap} />{jog(FWD)}<View style={styles.gap} /></View>
                <View style={styles.row}>{jog(LEFT)}<View style={styles.gap} />{jog(RIGHT)}</View>
                <View style={styles.row}><View style={styles.gap} />{jog(BACK)}<View style={styles.gap} /></View>
              </View>
              <View style={styles.zcol}>{jog(UP)}{jog(DOWN)}</View>
            </View>}
          </View>
        </View>
      </View>
      <View testID="front-foot-model" style={[styles.right, { borderColor: c.line, borderRadius: radius.lg, backgroundColor: c.panel2 }]}>
        <RobotModel3D active={focused} controls listenPresets={false} showPresetRow={false}
          initialOrbit={{ yaw: -0.9, pitch: 0.3 }} initialDist={2.8} gridSize={8} gridDivisions={16} backgroundColor={c.panel2} />
      </View>
      </View>
      {touch && (
        <>
          <View style={[styles.joyAbs, { left: joy.inset, bottom: joy.bottom }]}><Joystick size={joy.size} onMove={stick('left')} /></View>
          <View style={[styles.joyAbs, { right: joy.inset, bottom: joy.bottom }]}><Joystick size={joy.size} onMove={stick('right')} /></View>
        </>
      )}
    </View>
  );
}

const styles = StyleSheet.create({
  root: { flex: 1, minHeight: 0 },
  cols: { flex: 1, minHeight: 0, flexDirection: 'row', gap: 8, padding: 8 },
  joyAbs: { position: 'absolute', zIndex: 2 },
  left: { flex: 2, minWidth: 0, gap: 8 },
  right: { flex: 1, minWidth: 0, overflow: 'hidden', borderWidth: 1 },
  cam: { alignSelf: 'center', overflow: 'hidden', borderWidth: 1 },
  panel: { flexDirection: 'row', alignItems: 'center', gap: 12, padding: 10, borderWidth: 1 },
  cluster: { flex: 1, minWidth: 0, gap: 8, alignSelf: 'stretch' },
  toolbar: { flexDirection: 'row', flexWrap: 'wrap', alignItems: 'center', gap: 8 },
  switchRow: { flexDirection: 'row', alignItems: 'center', gap: 6 },
  jogs: { flex: 1, flexDirection: 'row', gap: 14 },
  stepCol: { width: 48, alignItems: 'center', gap: 3 },
  stepTrack: { flex: 1, width: 22, borderWidth: 1, borderRadius: 11, overflow: 'visible',
    ...(Platform.OS === 'web' ? { touchAction: 'none' as const, userSelect: 'none' as const } : {}) },
  stepMid: { position: 'absolute', top: '50%', left: 4, right: 4, height: 1 },
  stepThumb: { position: 'absolute', left: -2, width: 24, height: THUMB, borderRadius: THUMB / 2, borderWidth: 2 },
  cross: { flex: 3, gap: 6 },
  zcol: { flex: 1, gap: 6 },
  row: { flex: 1, flexDirection: 'row', gap: 6 },
  gap: { flex: 1 },
  jog: { flex: 1, alignItems: 'center', justifyContent: 'center', borderWidth: 1, minWidth: 44,
    ...(Platform.OS === 'web' ? { touchAction: 'none' as const, userSelect: 'none' as const } : {}) },
});

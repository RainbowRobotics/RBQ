import { useArmAvailable } from '@/lib/useArmAvailable';
import { ArmAutoStartModal } from '@/components/control/ArmAutoStartModal';
import { useCallback, useEffect, useState, useRef } from 'react';
import { useFocusEffect, useLocalSearchParams, useRouter, type Href } from 'expo-router';
import { isDemo } from '@/lib/demoFlag';
import { View, Text, Pressable, StyleSheet, useWindowDimensions, Modal as RNModal } from 'react-native';
import { useTheme } from '@/theme';
import { t } from '@/lib/i18n';
import { Tappable } from '@/components/anim';
import { AttitudeDial } from '@/components/AttitudeDial';
import { useTelemetry } from '@/store/telemetry';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { Screen } from '@/components/Screen';
import { TopBarHome } from '@/components/TopBar';
import { Joystick, JOY_SIZE } from '@/components/Joystick';
import { compactJoyLayout } from '@/lib/touchJoyLayout';
import { Viewport, SourceDropdownList } from '@/components/Viewport';
import { DrivePopover, ObsAvoidPopover, SignalPopover, EStopModal, AutoStartModal, MotionGridModal, useActiveMotion } from '@/components/control/overlays';
import { ModalSwap, Popover } from '@/components/ui/overlays';
import { gait, RL_GAIT } from '@/lib/gait';
import { ZmpCalibModal } from '@/components/ZmpCalibModal';
import { useZmpJob } from '@/store/zmpCalib';
import { AudioPopover, SoundPopover } from '@/components/control/AudioPopover';
import { LightPopover } from '@/components/control/LightPopover';
import { SlamModal } from '@/components/control/SlamModal';
import { RightPanel, ViewRow } from '@/components/control/RightPanel';
import { isPtzSourceKey } from '@/components/control/PtzOverlay';
import { useMedia } from '@/lib/media';
import { ShotToast } from '@/components/control/ShotToast';
import { ControlPopover } from '@/components/control/ControlPopover';
import { VisionPopover } from '@/components/control/VisionPopover';
import { ViewSettingsPopover } from '@/components/control/ViewSettingsPopover';
import { MODAL_ORIENTATIONS } from '@/components/ui/overlays';
import { FollowingStartAlert, HumanFollowingControls, followingAppRunning, following } from '@/components/panels/HumanFollowingControls';
import { HumanFollowingPopover } from '@/components/control/HumanFollowingPopover';
import { ArmPopover } from '@/components/control/ArmPopover';
import { usePtt } from '@/lib/ptt';
import { MotionButtons, usePadExtra } from '@/components/control/CompactControls';
import { setRailCardW, setDockAnchor } from '@/components/control/ToolRail';
import { ToolDock, PttButton, MediaDock, rightDockWidth, toolDockSize, DOCK_BTN_H, DOCK_GAP, TINY_BTN } from '@/components/control/ToolDock';
import { LeftPanel, LEFT_X, LEFT_W } from '@/components/control/LeftPanel';
import { useCompactH, useCompactW, useTinyW, EDGE, SOURCE_DD_W } from '@/lib/layout';
import { SpeedHud } from '@/components/SpeedHud';
import { GaitHud } from '@/components/GaitHud';
import { connection } from '@/lib/connection';
import { useDockingBannerShown } from '@/components/DockingBanner';
import { useDockView } from '@/store/dockView';
import { resolveTouchAxes } from '@/lib/touchAxes';
import { useRobot } from '@/store/robot';
import { useNotMine, useSpectating } from '@/lib/spectating';
import { SIM_SERIAL, useRobots } from '@/store/robots';
import type { MotionName } from '@/types/robot';
import { useInputMode, setControlScreenActive } from '@/store/inputMode';
import { useFeatureBottomLed, useFeatureWheel, useHasLidar, useHasPtz } from '@/store/capability';
import { useLedBottom } from '@/store/ledBottom';
import { ledNow, LED_SIDES } from '@/lib/ledBottom';
import { useFrontFootMode } from '@/store/frontFootMode';
import { useSettings, useSettingsHydrated } from '@/store/settings';
import { robotVersionDef, useRobotKind, viewRows as moduleViewRows, useVisibleControlTools, simRank, type ViewRowDef } from '@/modules/registry';

import { useMotionFav } from '@/store/motionFav';
import { useViewport, useBottomUse } from '@/store/viewport';
import { simEngine, useSimCourse } from '@/lib/simEngine';
import { levelById } from '@/lib/simCourse';
import { SimLevelMap } from '@/components/SimLevelMap';
import { SimResult } from '@/components/SimResult';
import { useSimFeedback } from '@/components/useSimFeedback';
import { goTop } from '@/lib/nav';
import { restErrorText } from '@/lib/errorText';

type Overlay = null | 'ctrl' | 'vision' | 'drive' | 'obsavoid' | 'humanfollowing' | 'gestures' | 'audio' | 'sound' | 'light' | 'signal' | 'motion' | 'estop' | 'autostart' | 'armAutostart' | 'slam' | 'arm' | 'zmpcalib' | 'zmpview' | `mod:${string}`;






const has3dScene = (key: string) => key === 'pose3d' || key === 'stairs';
let simMapShown = false;

function AutoStart({ onPress, disabled }: { onPress: () => void; disabled?: boolean }) {
  const { c, radius } = useTheme();
  return (
    <Tappable onPress={disabled ? undefined : onPress} accessibilityLabel={t('자동 기동')}
      style={[styles.auto, { backgroundColor: c.glass, borderRadius: radius.md, borderColor: disabled ? c.glassLine : 'rgba(63,185,80,0.5)' }]}>
      <View style={[styles.playTri, { borderLeftColor: disabled ? c.muted : c.green }]} />
      <Text style={[styles.autoTxt, { color: disabled ? c.muted : c.greenTx }]}>{t('자동 기동')}</Text>
    </Tappable>
  );
}

function ModernGyro() {
  const { c, fonts, radius } = useTheme();
  const tiny = useTinyW();
  const rpy = useTelemetry((s) => s.robot?.imu.rpy);
  const [big, setBig] = useState(false);
  const roll = rpy ? (rpy[0] * 180) / Math.PI : 0;
  const pitch = rpy ? (rpy[1] * 180) / Math.PI : 0;
  const size = big ? 104 : tiny ? 30 : 44;
  return (
    <Tappable onPress={() => setBig((v) => !v)}
      style={{ alignItems: 'center', gap: 3,
        backgroundColor: c.glass, borderColor: c.glassLine, borderWidth: 1, borderRadius: radius.md, padding: tiny && !big ? 3 : 5 }}>
      <AttitudeDial size={size} roll={roll} pitch={pitch}
        colors={{ sky: c.legacyHorizonSky, ground: c.legacyHorizonGround, line: '#FFFFFF', cross: c.accent, border: c.line }} />
      {big && (
        <Text style={{ color: c.muted, fontSize: 10, fontFamily: fonts.mono, fontWeight: '700' }}>
          R {roll.toFixed(2)}°  P {pitch.toFixed(2)}°
        </Text>
      )}
    </Tappable>
  );
}

export default function Home() {
  const hydrated = useSettingsHydrated();
  if (!hydrated) return null;
  return <ControlHome />;
}

function ControlHome() {
  const { c } = useTheme();
  const [open, setOpen] = useState<Overlay>(null);
  const [selectedGesture, setSelectedGesture] = useState<number | null>(null);
  const [gestureRefused, setGestureRefused] = useState('');
  useEffect(() => setGestureRefused(''), [open]);
  const sendGesture = (nm: string, sent: Promise<unknown>) => {
    setGestureRefused('');
    sent.catch((e) => setGestureRefused(`${nm} — ${restErrorText(e)}`));
  };
  const frontFootGait = useRobot((s) => s.robot?.gait_id);
  const frontFootActive = frontFootGait === RL_GAIT.RL_3LEG_FR_CONTROL_BASE_CMD
    || frontFootGait === RL_GAIT.RL_3LEG_FL_CONTROL_BASE_CMD;
  const frontFootMode = useFrontFootMode((s) => s.mode);
  const setFrontFootMode = useFrontFootMode((s) => s.setMode);
  const worldIkOn = useTelemetry((s) => !!s.frontFootRef?.active || s.frontFootRef?.controlMode === 4);
  const wasFrontFootActive = useRef(frontFootActive);
  useEffect(() => {
    if (wasFrontFootActive.current && !frontFootActive) { setFrontFootMode(null); }
    wasFrontFootActive.current = frontFootActive;
  }, [frontFootActive, setFrontFootMode]);
  const interactionEnabled = (selectedGesture === 3 || selectedGesture === 4)
    && frontFootActive;
  const handshakeTimer = useRef<ReturnType<typeof setInterval> | null>(null);
  const stopHandshake = useCallback(() => {
    if (!handshakeTimer.current) return;
    clearInterval(handshakeTimer.current);
    handshakeTimer.current = null;
    gait.frontFootInteraction(false).catch(console.warn);
  }, []);
  useEffect(() => {
    if (open !== 'gestures' || selectedGesture !== 4 || !interactionEnabled) stopHandshake();
  }, [open, selectedGesture, interactionEnabled, stopHandshake]);
  useEffect(() => () => stopHandshake(), [stopHandshake]);
  const spectating = useSpectating();
  useEffect(() => {
    if (spectating) {
      setOpen((o) => (o === 'estop' || o === 'signal' ? o : null));
    }
  }, [spectating]);
  const hasArm = useArmAvailable();
  const bottomLed = useFeatureBottomLed();
  const lightOn = useLedBottom((s) => {
    const c = ledNow(s.live, s.live?.receivedAt ?? 0);
    return !!c && LED_SIDES.some((sd) => c[sd].mode !== 'off');
  });
  useEffect(() => { if (!hasArm) setOpen(v => v === 'arm' ? null : v); }, [hasArm]);
  const hasLidar = useHasLidar();
  const robotVersion = useSettings((s) => s.robotVersion);
  const slamAvail = hasLidar || !!robotVersionDef(robotVersion)?.slamWithoutLidar;
  const insets = useSafeAreaInsets();
  const [vpVoid, setVpVoid] = useState({ side: 0, bottom: 0 });
  const room = vpVoid.side - Math.max(insets.left, insets.right) - LEFT_X - 8;
  const narrow = useCompactW();
  const cardW = room >= LEFT_W ? LEFT_W : room >= 44 ? Math.floor(room) : narrow ? 60 : LEFT_W;
  useEffect(() => { setRailCardW(cardW); }, [cardW]);
  const cardsOverVideo = room < 44;
  const vpKey = useViewport((s) => s.key);
  const isSim = vpKey === 'sim';
  const setVpKey = useViewport((s) => s.setKey);
  const hasPtz = useHasPtz();
  const viewMode = useViewport((s) => s.viewMode);
  const dockViewOpen = useDockView((s) => s.open);
  const docksHidden = !!viewMode?.hideDocks || dockViewOpen;
  const prevVpKeyRef = useRef<string>('front');
  const vpOpen = useViewport((s) => s.ddOpen);
  const setVpOpen = (v: boolean | ((p: boolean) => boolean)) =>
    useViewport.getState().setDdOpen(typeof v === 'function' ? v(useViewport.getState().ddOpen) : v);
  useEffect(() => () => { useViewport.getState().setDdOpen(false); useViewport.getState().setBarPopOpen(false); }, []);
  useEffect(() => { useViewport.getState().setBarPopOpen(open === 'signal'); }, [open]);
  const [favTarget, setFavTarget] = useState<number | null>(null);
  const controlOn = useRobot((s) => !!s.robot?.control_started);
  const isMine = useRobot((s) => s.isMine);
  const notMine = useNotMine();
  useEffect(() => { if (notMine) setOpen((o) => (o === 'autostart' ? null : o)); }, [notMine]);
  const conn = useRobot((s) => s.conn);
  const activeMotion = useActiveMotion();
  const padExtra = usePadExtra();
  const inputMode = useInputMode();
  const panelMode = inputMode !== 'touch';
  const compactH = useCompactH();
  const tiny = useTinyW();
  const { width: winW, height: winH } = useWindowDimensions();
  const [topRightW, setTopRightW] = useState(0);
  const ddBelow = topRightW > 0 && winW / 2 - SOURCE_DD_W / 2 - 8 < topRightW + EDGE + insets.right;
  useEffect(() => { useViewport.getState().setDdBelow(ddBelow); return () => useViewport.getState().setDdBelow(false); }, [ddBelow]);
  const { gutter, size: joySize, inset: joyInset } = compactJoyLayout(winW, winH);
  const fullBleed = true;
  const router = useRouter();
  const kindRoute = useRobotKind()?.route;
  useEffect(() => { if (kindRoute) goTop(kindRoute as Href); }, [kindRoute, router]);
  const { resume } = useLocalSearchParams<{ resume?: string }>();
  useEffect(() => {
    if (resume !== 'zmp') return;
    router.setParams({ resume: undefined });
    if (useZmpJob.getState().startRun != null) setOpen('zmpview');
  }, [resume]); // eslint-disable-line react-hooks/exhaustive-deps
  const pttListen = usePtt((s) => s.listen);
  const extJoyOn = useTelemetry((s) => !!s.robot?.extJoy);

  const [sceneOpenG, setSceneOpenG] = useState(false);
  const recording = useMedia((s) => s.recordingPath != null);
  const [gaugeW, setGaugeW] = useState(0);
  const accessLevel = useSettings((s) => s.accessLevel);
  const featureWheel = useFeatureWheel();
  const serial = useRobots((st) => st.currentSerial);
  const followingApp = useTelemetry(followingAppRunning);
  const followingWalk = useTelemetry(following);
  const showHumanFollowing = accessLevel >= 2 && !isSim && serial !== SIM_SERIAL && !notMine;
  useEffect(() => {
    if (!showHumanFollowing && open === 'humanfollowing') setOpen(null);
  }, [showHumanFollowing, open]);
  const obsAvoidTool = !isSim && accessLevel >= 2
    ? { key: 'obsavoid', icon: 'warn' as const, label: t('장애물회피'), open: open === 'obsavoid', onPress: () => setOpen(open === 'obsavoid' ? null : 'obsavoid') }
    : null;
  const modTools = useVisibleControlTools();
  const ModPanel = modTools.find((m) => open === `mod:${m.key}`)?.Panel;
  const TOOLS = [
    { key: 'drive', icon: 'sliders' as const, label: t('주행'), open: open === 'drive', onPress: () => setOpen(open === 'drive' ? null : 'drive') },
    ...(hasArm && !isSim ? [{ key: 'arm', icon: 'hand' as const, label: t('팔'), open: open === 'arm', onPress: () => setOpen(open === 'arm' ? null : 'arm') }] : []),
    { key: 'ctrl', icon: 'gamepad' as const, label: t('조종'), open: open === 'ctrl', dot: extJoyOn,
      onPress: () => setOpen(open === 'ctrl' ? null : 'ctrl') },
    ...(obsAvoidTool ? [obsAvoidTool] : []),
    ...(showHumanFollowing ? [{ key: 'humanfollowing', icon: 'track' as const, label: t('사람 추종'),
      open: open === 'humanfollowing', onPress: () => setOpen(open === 'humanfollowing' ? null : 'humanfollowing') }] : []),
    ...(!isSim && !featureWheel ? [{ key: 'gestures', icon: 'quadLegLifted' as const,
      label: t('제스처'), open: open === 'gestures',
      onPress: () => setOpen(open === 'gestures' ? null : 'gestures') }] : []),
    ...modTools.map((m) => ({ key: m.key, icon: m.icon, label: t(m.label), open: open === `mod:${m.key}`,
      onPress: () => setOpen(open === `mod:${m.key}` ? null : `mod:${m.key}`) })),
  ];
  const [levelsOpen, setLevelsOpen] = useState(false);
  const [rankOf, setRankOf] = useState<string | null>(null);
  const SimRank = simRank.Modal;
  useEffect(() => { if (isSim && !simMapShown) { simMapShown = true; setLevelsOpen(true); } }, [isSim]);
  const LEFT_TOOLS = isSim ? [
    ...TOOLS.filter((x) => x.key === 'drive'),
    { key: 'level', icon: 'route' as const, label: t('레벨'), open: levelsOpen, onPress: () => setLevelsOpen(true) },
    { key: 'reset', icon: 'recover' as const, label: t('리셋'), open: false, onPress: () => simEngine.reset() },
  ] : TOOLS;
  const padBottom = (compactH ? 30 : EDGE) + insets.bottom;
  const dockPos = panelMode ? { left: 4 + insets.left, bottom: padBottom }
    : compactH ? { left: joyInset + joySize + 10, bottom: 12 }
    : { left: 24 + JOY_SIZE + 12, bottom: 22 };
  const pttPos = panelMode ? { right: 4 + insets.right, bottom: padBottom }
    : compactH ? { right: joyInset + joySize + 10, bottom: 12 }
    : { right: 24 + JOY_SIZE + 12, bottom: 22 };
  const mediaVertical = !tiny && winW - pttPos.right - rightDockWidth(compactH) < winW / 2 + gaugeW / 2 + 8;
  const dockSize = toolDockSize(LEFT_TOOLS.length, winW / 2 - gaugeW / 2 - 8 - dockPos.left, compactH, tiny);
  useEffect(() => { setDockAnchor({ left: dockPos.left, bottom: dockPos.bottom + dockSize.height + 8 }); }, [dockPos.left, dockPos.bottom, dockSize.height]);
  const onCenterDockLayout = useBottomUse('dock', dockPos.bottom);


  const speedHud = useSettings((x) => x.speedHud);
  const gyroOn = useSettings((x) => x.gyroWidgetEnabled);
  const simCourse = useSimCourse();
  const [seenResult, setSeenResult] = useState<object | null>(null);
  const result = isSim && simCourse?.course.result !== seenResult ? simCourse?.course.result : null;
  useSimFeedback(isSim ? simCourse?.course.passed ?? 0 : 0, result);
  const viewRows = (
    <>
      <ViewRow icon="search" label={t('비전')} on={open === 'vision'}
        onPress={() => setOpen(open === 'vision' ? null : 'vision')} />
      {has3dScene(vpKey) && <ViewRow icon="box" label={t('3D 씬')} on={sceneOpenG} onPress={() => setSceneOpenG(!sceneOpenG)} />}
      <ViewRow icon="mic" label={t('오디오')} on={open === 'audio'} dot={pttListen || recording}
        onPress={() => setOpen(open === 'audio' ? null : 'audio')} />
      {bottomLed && (
        <ViewRow icon="bulb" label={t('라이트')} on={open === 'light'} dot={lightOn}
          onPress={() => setOpen(open === 'light' ? null : 'light')} />
      )}
      {slamAvail && (
        <ViewRow icon="route" label="SLAM" on={open === 'slam'} onPress={() => setOpen(open === 'slam' ? null : 'slam')} />
      )}
      {hasPtz && (
        <ViewRow icon="ptz" label={t('PTZ')} on={isPtzSourceKey(vpKey) && !viewMode}
          onPress={() => {
            if (isPtzSourceKey(vpKey) && !viewMode) { setVpKey(prevVpKeyRef.current); return; }
            viewMode?.exit();
            prevVpKeyRef.current = useViewport.getState().key;
            setVpKey('cctv');
          }} />
      )}
      {moduleViewRows.map((r) => <ModuleViewRow key={r.key} def={r} />)}
    </>
  );

  const { show: dockingShown } = useDockingBannerShown();
  const gpOneStick = useSettings((s) => s.gpOneStick);
  const padRef = useRef({ left: { x: 0, y: 0 }, right: { x: 0, y: 0 } });
  useEffect(() => () => {
    padRef.current = { left: { x: 0, y: 0 }, right: { x: 0, y: 0 } };
    connection.setAxes('L', 0, 0);
    connection.setAxes('R', 0, 0);
  }, [compactH, panelMode, dockViewOpen]);
  useEffect(() => () => { connection.setAxes('L', 0, 0); connection.setAxes('R', 0, 0); }, []);
  const [followingStartError, setFollowingStartError] = useState('');
  const [homeFocused, setHomeFocused] = useState(false);
  useFocusEffect(useCallback(() => {
    setControlScreenActive(true);
    setHomeFocused(true);
    return () => {
      setControlScreenActive(false);
      setHomeFocused(false);
      padRef.current = { left: { x: 0, y: 0 }, right: { x: 0, y: 0 } };
      connection.setAxes('L', 0, 0);
      connection.setAxes('R', 0, 0);
    };
  }, []));
  useEffect(() => {
    if (homeFocused && !isSim && frontFootActive && (frontFootMode !== 'gesture' || worldIkOn)) router.replace('/front-foot');
  }, [homeFocused, isSim, frontFootActive, frontFootMode, worldIkOn, router]);
  useEffect(() => {
    if (isSim || isDemo() || conn === 'connected') return;
    const id = setTimeout(() => { if (useRobot.getState().conn !== 'connected') goTop('/hub'); }, 8000);
    return () => clearTimeout(id);
  }, [conn, isSim, router]);
  const serial0 = useRef(serial);
  useEffect(() => {
    if (isSim || isDemo() || serial === serial0.current) return;
    goTop('/hub');
  }, [serial, isSim, router]);
  const close = useCallback(() => setOpen(null), []);
  useEffect(() => { if (!has3dScene(vpKey)) setSceneOpenG(false); }, [vpKey]);
  return (
    <Screen bleed>
      <View style={styles.stage}>
        <View
          style={fullBleed
            ? StyleSheet.absoluteFill
            : styles.centerCol}
          pointerEvents="box-none">
          <Viewport
            followingFront={homeFocused && showHumanFollowing && followingApp === true && !viewMode}
            selectedKey={vpKey}
            onSelect={(k) => { setVpKey(k); setVpOpen(false); }}
            onToggleOpen={() => setVpOpen((v) => !v)}
            maximized={fullBleed}
            onVoid={setVpVoid}
            topInset={ddBelow ? 56 : 0}
            compact={compactH}
            sideReserve={undefined}
            bottomReserve={controlOn ? (speedHud ? 150 : 110) : 250}
            chrome
          />
        </View>
        <View style={[styles.centerDock, { bottom: dockPos.bottom }]} pointerEvents="box-none" onLayout={onCenterDockLayout}>
          {showHumanFollowing && followingWalk === true && <HumanFollowingControls control="stop" />}
          {!controlOn && !isSim && (
            <AutoStart disabled={conn !== 'connected'} onPress={() => setOpen('autostart')} />
          )}
          {!docksHidden && <View style={styles.gauges} pointerEvents="box-none" onLayout={(e) => setGaugeW(e.nativeEvent.layout.width)}>
            {gyroOn && (conn === 'connected' || isSim) && <ModernGyro />}
            {speedHud && ((!dockingShown && !dockViewOpen) || isSim) && <SpeedHud dense={compactH} />}
          </View>}
        </View>
        {compactH && <GaitHud bottom={8 + insets.bottom} left={6} />}
        {!isSim && !dockViewOpen && (
          <RightPanel inset={insets.right} title="관측" overVideo={cardsOverVideo} width={cardW} topInset={56} bottomReserve={panelMode ? 30 : joySize + 24}>
            {viewRows}
          </RightPanel>
        )}
        {dockViewOpen ? null : panelMode ? (
          compactH ? (
            <>
              {!isSim && <LeftPanel inset={insets.left} overVideo={cardsOverVideo} width={cardW} topInset={56}
                bottomReserve={dockPos.bottom + dockSize.height + 8}>
                <MotionButtons active={activeMotion} extra={padExtra}
                  onSelect={(m: MotionName) => connection.pickMotion(m)}
                  onMore={() => { setFavTarget(null); setOpen('motion'); }} />
              </LeftPanel>}
            </>
          ) : (
            <>
              {!isSim && <LeftPanel inset={insets.left} overVideo={cardsOverVideo} width={cardW} topInset={56} bottomReserve={dockPos.bottom + dockSize.height + 8}>
                <MotionButtons active={activeMotion} extra={padExtra}
                  onSelect={(m: MotionName) => connection.pickMotion(m)}
                  onMore={() => { setFavTarget(null); setOpen('motion'); }} />
              </LeftPanel>}
            </>
          )
        ) : compactH ? (
          <>
            <View
              style={[styles.joyAbs, styles.joyCompact, { left: joyInset }]}>
              <Joystick size={joySize}
                onMove={(nx, ny) => {
                  padRef.current.left = { x: nx, y: ny };
                  const { L, R } = resolveTouchAxes(gpOneStick, padRef.current.left, padRef.current.right);
                  connection.setAxes('L', L.x, L.y);
                  connection.setAxes('R', R.x, R.y);
                }}
              />
            </View>
            <View
              style={[styles.joyAbs, styles.joyCompact, { right: joyInset }]}>
              <Joystick size={joySize}
                onMove={(nx, ny) => {
                  padRef.current.right = { x: nx, y: ny };
                  const { L, R } = resolveTouchAxes(gpOneStick, padRef.current.left, padRef.current.right);
                  connection.setAxes('L', L.x, L.y);
                  connection.setAxes('R', R.x, R.y);
                }}
              />
            </View>
            {!isSim && <LeftPanel inset={insets.left} overVideo={cardsOverVideo} width={cardW} topInset={56}
              bottomReserve={joySize + 24}>
              <MotionButtons active={activeMotion} extra={padExtra}
   onSelect={(m: MotionName) => connection.pickMotion(m)}
   onMore={() => { setFavTarget(null); setOpen('motion'); }} />
            </LeftPanel>}
          </>
        ) : (
          <>
            <View
              style={[styles.joyAbs, { left: 24 }]}>
              <Joystick
                onMove={(nx, ny) => {
                  padRef.current.left = { x: nx, y: ny };
                  const { L, R } = resolveTouchAxes(gpOneStick, padRef.current.left, padRef.current.right);
                  connection.setAxes('L', L.x, L.y);
                  connection.setAxes('R', R.x, R.y);
                }}
              />
            </View>
            <View
              style={[styles.joyAbs, { right: 24 }]}>
              <Joystick
                onMove={(nx, ny) => {
                  padRef.current.right = { x: nx, y: ny };
                  const { L, R } = resolveTouchAxes(gpOneStick, padRef.current.left, padRef.current.right);
                  connection.setAxes('L', L.x, L.y);
                  connection.setAxes('R', R.x, R.y);
                }}
              />
            </View>
            {!isSim && <LeftPanel inset={insets.left} overVideo={cardsOverVideo} width={cardW} topInset={56}
              bottomReserve={182}>
              <MotionButtons active={activeMotion} extra={padExtra}
   onSelect={(m: MotionName) => connection.pickMotion(m)}
   onMore={() => { setFavTarget(null); setOpen('motion'); }} />
            </LeftPanel>}
          </>
        )}
        {!docksHidden && <ToolDock tools={LEFT_TOOLS} left={dockPos.left} bottom={dockPos.bottom} width={dockSize.width} compact={compactH} tiny={tiny} />}
        {open === 'gestures' && (
          <Popover onClose={close} scroll={false}
            style={{ left: dockPos.left, bottom: dockPos.bottom + dockSize.height + 8, width: Math.min(380, winW - 24) }}>
            <Text style={{ color: c.text, fontWeight: '700', marginBottom: 8 }}>{t('제스처')}</Text>
            <View style={{ flexDirection: 'row', gap: 6, marginBottom: 6 }}>
              {([['손인사', 2], ['하이파이브', 3], ['악수', 4], ['경례', 1]] as const).map(([label, id]) => (
                <Tappable key={id} onPress={() => {
                  stopHandshake();
                  setSelectedGesture(id);
                  setFrontFootMode('gesture');
                  sendGesture(t(label), gait.frontFootGesture(id));
                }} accessibilityLabel={t(label)}
                  style={{ flex: 1, minHeight: 42, alignItems: 'center', justifyContent: 'center', borderWidth: 1,
                    borderColor: selectedGesture === id ? c.accent : c.glassLine, borderRadius: 8,
                    backgroundColor: selectedGesture === id ? 'rgba(77,156,245,0.22)' : c.glass }}>
                  <Text numberOfLines={1} style={{ color: c.text, fontSize: 12 }}>{t(label)}</Text>
                </Tappable>
              ))}
            </View>
            <View style={{ flexDirection: 'row', gap: 6 }}>
              <Pressable disabled={!interactionEnabled}
                onPressIn={() => {
                  if (selectedGesture !== 4 || handshakeTimer.current) return;
                  sendGesture(t('상호작용'), gait.frontFootInteraction(true));
                  handshakeTimer.current = setInterval(() => gait.frontFootInteraction(true).catch(console.warn), 100);
                }}
                onPressOut={stopHandshake}
                onPress={() => {
                  if (selectedGesture === 3) sendGesture(t('상호작용'), gait.frontFootInteraction(true));
                }}
                style={{ flex: 1, minHeight: 42, alignItems: 'center', justifyContent: 'center', borderWidth: 1,
                  borderColor: c.glassLine, borderRadius: 8, backgroundColor: c.glass,
                  opacity: interactionEnabled ? 1 : 0.35 }}>
                <Text style={{ color: c.text, fontSize: 12 }}>{t('상호작용')}</Text>
              </Pressable>
              <Tappable onPress={() => { stopHandshake(); setSelectedGesture(null); sendGesture(t('제스처 종료'), gait.frontFootGesture(0)); }}
                style={{ flex: 1, minHeight: 42, alignItems: 'center', justifyContent: 'center', borderWidth: 1,
                  borderColor: 'rgba(231,51,28,0.65)', borderRadius: 8, backgroundColor: 'rgba(231,51,28,0.18)' }}>
                <Text style={{ color: c.redTx, fontSize: 12, fontWeight: '700' }}>{t('제스처 종료') === 'End gesture' ? 'End' : '종료'}</Text>
              </Tappable>
            </View>
            {!!gestureRefused && <Text style={{ color: c.amberTx, fontSize: 12, textAlign: 'center', marginTop: 8 }}>{gestureRefused}</Text>}
          </Popover>
        )}
        {!isSim && !docksHidden && <PttButton right={pttPos.right} bottom={pttPos.bottom} compact={compactH} tiny={tiny} />}
        {!isSim && !docksHidden && <MediaDock right={pttPos.right} bottom={pttPos.bottom} compact={compactH} tiny={tiny} vertical={mediaVertical}
          soundOpen={open === 'sound'} onSound={() => setOpen(open === 'sound' ? null : 'sound')} />}
      </View>
      <View style={styles.barOverlay} pointerEvents="box-none">
        <TopBarHome onSignal={() => setOpen('signal')} onEStop={() => setOpen('estop')} onRightWidth={setTopRightW} ddInBar={!ddBelow} />
      </View>
      <SourceDropdownList open={vpOpen} selectedKey={vpKey}
        onSelect={(k) => { setVpKey(k); setVpOpen(false); }} onToggleOpen={() => setVpOpen((v) => !v)}
        style={ddBelow ? { top: 56 } : undefined}
      />

      {homeFocused && conn === 'connected' && isMine && followingWalk !== true && <FollowingStartAlert key={serial}
        message={followingStartError} onMessage={setFollowingStartError} />}
      {open === 'ctrl' && <ControlPopover onClose={close} />}
      {open === 'vision' && <VisionPopover onClose={close} />}
      {open === 'drive' && <DrivePopover onClose={close} />}
      {open === 'obsavoid' && <ObsAvoidPopover onClose={close} />}
      {open === 'humanfollowing' && showHumanFollowing && <HumanFollowingPopover onClose={close} onFront={() => { setVpKey('front'); close(); }} />}
      {open === 'audio' && <AudioPopover onClose={close} />}
      {open === 'light' && <LightPopover onClose={close} />}
      {open === 'sound' && <SoundPopover onClose={close} right={pttPos.right}
        bottom={pttPos.bottom + ((tiny ? TINY_BTN : compactH ? 40 : DOCK_BTN_H) + DOCK_GAP) * (mediaVertical ? 3 : 1) + 2} />}
      <ModalSwap>{!homeFocused ? null : isSim && rankOf && SimRank ? (
        <SimRank levelId={rankOf} onClose={() => setRankOf(null)}
          onLeave={() => { setRankOf(null); setLevelsOpen(false); setSeenResult(simCourse?.course.result ?? null); }} />
      ) : isSim && levelsOpen ? (
        <SimLevelMap current={simCourse?.map ?? ''} onClose={() => setLevelsOpen(false)}
          onPick={(id) => { setSeenResult(simCourse?.course.result ?? null); setLevelsOpen(false); simEngine.setMap(id); }}
          onSkip={simCourse?.course.canSkip ? () => { setLevelsOpen(false); simEngine.skip(); } : undefined}
          onRank={SimRank ? setRankOf : undefined} />
      ) : result && simCourse && levelById(simCourse.map) ? (
        <SimResult map={simCourse.map} result={result} falls={simCourse.course.falls}
          onNext={(id) => { setSeenResult(result); simEngine.setMap(id); }}
          onRetry={() => { setSeenResult(result); simEngine.reset(); }}
          onLevels={() => { setSeenResult(result); setLevelsOpen(true); }}
          onClose={() => setSeenResult(result)}
          onRank={SimRank ? () => setRankOf(simCourse.map) : undefined} />
      ) : null}</ModalSwap>
      <ShotToast />
      {sceneOpenG && (
        <RNModal supportedOrientations={MODAL_ORIENTATIONS} transparent visible animationType="fade" onRequestClose={() => setSceneOpenG(false)}>
          <ViewSettingsPopover onClose={() => setSceneOpenG(false)} />
        </RNModal>
      )}
      {open === 'slam' && <SlamModal onClose={close} />}
      {ModPanel && <ModPanel onClose={close} />}
      {open === 'arm' && hasArm && (
        <ArmPopover onClose={close}
          onManual={() => { close(); router.replace('/arm-manual'); }}
          onMotion={() => { close(); router.replace('/arm-motion'); }} />
      )}
      {open === 'signal' && <SignalPopover onClose={close} autoStart={isMine} armAutoStart={!isSim && isMine} />}
      {open === 'estop' && <EStopModal onClose={close} />}
      {open === 'autostart' && <AutoStartModal onClose={close} />}
      {open === 'armAutostart' && <ArmAutoStartModal onClose={close} />}
      {(open === 'zmpcalib' || open === 'zmpview') && <ZmpCalibModal onClose={close} resume={open === 'zmpview'} />}
      {open === 'motion' && (
        <MotionGridModal
          danger={favTarget == null}
          onClose={close}
          followingControls={showHumanFollowing && <HumanFollowingControls control="walk" onApplied={close} startError={followingStartError} onStartError={setFollowingStartError} />}
          onZmpCalib={() => setOpen('zmpcalib')}
          onFrontFootPick={(m, mode) => { setFrontFootMode(mode); connection.sendMotion(m); }}
          onPick={(m) => {
            connection.pickMotion(m);
            if (favTarget != null) useMotionFav.getState().setSlot(favTarget, m);
          }}
        />
      )}
    </Screen>
  );
}

const styles = StyleSheet.create({
  stage: { flex: 1, position: 'relative' },
  barOverlay: { position: 'absolute', top: 0, left: 0, right: 0, zIndex: 30 },
  centerCol: { position: 'absolute', left: 0, right: 0, top: 18, alignItems: 'center' },
  joyAbs: { position: 'absolute', bottom: 22, zIndex: 2 },
  joyCompact: { bottom: 12 },
  centerDock: { position: 'absolute', left: 0, right: 0, bottom: 12, alignItems: 'center', gap: 8, zIndex: 5 },
  gauges: { flexDirection: 'row', alignItems: 'flex-end', gap: 8 },
  auto: { flexDirection: 'row', alignItems: 'center', gap: 9, height: 34, paddingHorizontal: 14, borderWidth: 1 },
  playTri: { width: 0, height: 0, borderLeftWidth: 9, borderTopWidth: 6, borderBottomWidth: 6, borderTopColor: 'transparent', borderBottomColor: 'transparent' },
  autoTxt: { fontWeight: '600', fontSize: 12 },
});

function ModuleViewRow({ def }: { def: ViewRowDef }) {
  const visible = def.useVisible();
  const active = def.useActive();
  if (!visible) return null;
  return <ViewRow icon={def.icon} label={t(def.label)} on={active} onPress={def.onPress} />;
}

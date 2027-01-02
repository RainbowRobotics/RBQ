import { beforeEach, describe, expect, it, vi } from 'vitest';
import { button, findAll, flush, mount, press, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  any: () => new Proxy({}, { has: () => true, get: (_, k) => (typeof k === 'symbol' || k === 'then' ? undefined : k.startsWith('use') ? () => ({}) : k) }),
  told: [] as unknown[], sent: [] as string[], refuse: true,
}));
vi.mock('react-native', () => ({
  View: 'View', Text: 'Text', Pressable: 'Pressable', Image: 'Image', ScrollView: 'ScrollView', Modal: 'Modal', Animated: { View: 'View' }, Easing: {}, Platform: { OS: 'android' },
  StyleSheet: { create: (s: unknown) => s, absoluteFill: {} }, useWindowDimensions: () => ({ width: 1280, height: 800 }),
}));
vi.mock('react-native-safe-area-context', () => ({ useSafeAreaInsets: () => ({ left: 0, right: 0, bottom: 0 }) }));
vi.mock('expo-linear-gradient', () => ({ LinearGradient: 'LinearGradient' }));
vi.mock('expo-router', () => ({ useRouter: () => ({}), useFocusEffect: () => {}, useLocalSearchParams: () => ({}) }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {}, fonts: {} }) }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.told.push(a); } }));
vi.mock('@/lib/commandBus', async (original) => {
  const real = await original<typeof import('@/lib/commandBus')>();
  return {
    ...real,
    dcCommand: async (_method: string, path: string) => {
      h.sent.push(path);
      if (h.refuse) throw Object.assign(new Error(`${path} → 403 (not owner)`), { status: 403 });
      return {};
    },
    streamerCommand: async (_method: string, path: string) => {
      if (path === '/api/vision/program') return {};
      h.sent.push(path);
      if (h.refuse) throw real.commandRefused(path, 503, { error: 'vision ipc not ready' });
      return {};
    },
  };
});
vi.mock('@/lib/connection', () => ({ connection: { sendMotion() {}, setAxes() {} } }));
vi.mock('@/lib/nav', h.any);
vi.mock('@/lib/slamnav', () => {
  const useSlamnav = Object.assign((f: (s: unknown) => unknown) => f({}), { getState: () => ({}), subscribe: () => () => {} });
  return { useSlamnav, useSlamnavSession() {}, useSlamUi: () => undefined, setSlamResult() {}, slamCmd: async () => true, slamStart: async () => true };
});
vi.mock('@/store/robots', () => ({ useRobots: Object.assign(() => null, { getState: () => ({}), subscribe: () => () => {} }), useRobotReady: () => true, SIM_SERIAL: '__sim__' }));
vi.mock('@/lib/useTripPoll', () => ({ useTripPoll() {} }));
vi.mock('@/lib/useFocusedInterval', () => ({ useFocusedInterval() {} }));
vi.mock('@/lib/visionSources', () => ({ useAvailableSources: () => [] }));
vi.mock('@/lib/media', h.any);
vi.mock('@/lib/ptt', h.any);
vi.mock('@/lib/sounds', () => ({ SOUNDS: [] }));
vi.mock('@/lib/webrtcClient', h.any);
vi.mock('@/lib/resolveEndpoints', h.any);
vi.mock('@/lib/robotTlsPlatform', h.any);
vi.mock('@/lib/gamepad/manager', h.any);
vi.mock('@/components/Icon', h.any);
vi.mock('@/components/ui/overlays', h.any);
vi.mock('@/components/ui/controls', h.any);
vi.mock('@/components/ui/ConfirmModal', h.any);
vi.mock('@/components/ui/AccessPrompt', h.any);
vi.mock('@/components/Screen', h.any);
vi.mock('@/components/hub/HubHeader', h.any);
vi.mock('@/components/Battery', h.any);
vi.mock('@/components/SignalStrength', h.any);
vi.mock('@/components/QuitButton', h.any);
vi.mock('@/components/LogoMenu', h.any);
vi.mock('@/components/LogBadge', h.any);
vi.mock('@/components/LogToasts', h.any);
vi.mock('@/components/JobBanners', h.any);
vi.mock('@/components/HealthBanner', h.any);
vi.mock('@/components/DockingBanner', h.any);
vi.mock('@/components/LanOfferBanner', h.any);
vi.mock('@/components/BoardFirmwareBanner', h.any);
vi.mock('@/components/AutoUpdate', h.any);
vi.mock('@/components/CameraCalib', h.any);
vi.mock('@/components/CameraCheckModals', h.any);
vi.mock('@/components/GamepadInputMap', h.any);
vi.mock('@/components/StateTables', h.any);
vi.mock('@/components/AttitudeDial', h.any);
vi.mock('@/components/dashboard/cards', () => ({
  Bar: 'Bar', Card: 'Card', KV: 'KV', SRow: 'SRow', SubHead: 'SubHead', CardGrid: { Provider: 'Provider' }, ds: {}, NUM() {}, bootAt() {}, uptime() {},
}));
vi.mock('@/components/dashboard/RobotSerialDialog', h.any);
vi.mock('@/components/dashboard/GpsDataModal', h.any);
vi.mock('@/components/dashboard/RpcPerf', () => ({ tempLimits: () => ({ high: 90 }) }));
vi.mock('@/components/panels/FdPowerPanel', () => ({ usePduFd() {} }));
vi.mock('@/components/panels/AutostartDetail', h.any);
vi.mock('@/components/panels/settings/common', h.any);
vi.mock('@/components/control/ToolRail', () => ({ dockAnchor() {}, railAnchor() {}, setRailCardW() {}, setDockAnchor() {} }));
vi.mock('@/components/control/RecoveryPanel', h.any);
vi.mock('@/components/control/healthCheck', () => ({ healthCheckBlock: () => null }));
vi.mock('@/components/control/ArmAutoStartModal', h.any);
vi.mock('@/components/Joystick', h.any);
vi.mock('@/components/Viewport', h.any);
vi.mock('@/components/SpeedHud', h.any);
vi.mock('@/components/GaitHud', h.any);
vi.mock('@/components/SimLevelMap', h.any);
vi.mock('@/components/SimResult', h.any);
vi.mock('@/components/useSimFeedback', h.any);
vi.mock('@/components/ZmpCalibModal', h.any);
vi.mock('@/components/panels/HumanFollowingControls', () => ({ FollowingStartAlert: 'FollowingStartAlert', HumanFollowingControls: 'HumanFollowingControls', followingAppRunning() {}, following() {} }));
vi.mock('@/components/control/LeftPanel', h.any);
vi.mock('@/components/control/RightPanel', h.any);
vi.mock('@/components/control/CompactControls', h.any);
vi.mock('@/components/control/PtzOverlay', h.any);
vi.mock('@/components/control/ShotToast', h.any);
vi.mock('@/components/control/AudioPopover', h.any);
vi.mock('@/components/control/LightPopover', h.any);
vi.mock('@/components/control/ViewSettingsPopover', h.any);
vi.mock('@/components/control/HumanFollowingPopover', h.any);
vi.mock('@/components/control/ArmPopover', h.any);

import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import { useTelemetry } from '@/store/telemetry';
import { useFeatures } from '@/store/capability';
import { GamepadPanel } from '@/components/panels/settings/GamepadPanel';
import { AutoStartSteps } from '@/components/panels/CommissioningPanel';
import { ControlPopover } from '@/components/control/ControlPopover';
import { SlamModal } from '@/components/control/SlamModal';
import { DrivePopover, MotionGridModal, ObsAvoidPopover, SignalPopover } from '@/components/control/overlays';
import { HlcChip } from '@/components/TopBar';
import Dashboard from '@/app/dashboard';
import Home from '@/app/index';
import { slamTaskCancel } from '@/lib/slamEdit';

const onClose = () => {};
type El = ReturnType<typeof findAll>[number];
const one = (tree: unknown, pred: (p: El['props']) => boolean) => findAll(tree, (e) => pred(e.props))[0].props;
const gait = (gait_id: number) => useRobot.setState({ robot: { gait_id } as never });

const EXT = '외부 조종 (SLAM·SDK) — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요';
const cmd = (name: string) => `${name} — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요`;
const drive = (id: number) => () => { gait(id); press(mount(() => DrivePopover({ onClose })).tree, 'Vision Walk ✓'); };
const grid = (label: string) => () => press(mount(() => MotionGridModal({ onClose, danger: true })).tree, label);
const sig = (nm: string) => () => one(mount(() => SignalPopover({ onClose })).tree, (p) => p.nm === nm).onFix();
const rowOf = (popover: typeof ObsAvoidPopover, name: string) => {
  const e = findAll(mount(() => popover({ onClose })).tree, (x) => (x.type as { name?: string }).name === name)[0] as { type: (p: object) => unknown; props: object };
  return mount(() => e.type(e.props)).tree;
};
const obsRow = (name: string) => rowOf(ObsAvoidPopover, name);
const stair = (nm: string) => () => { gait(48); flip(rowOf(DrivePopover, 'StairMapRows'), nm, true); };
const flip = (tree: unknown, nm: string, v: boolean) => one(tree, (p) => p.accessibilityLabel === nm).onChange(v);
const slide = (name: string) => () => one(obsRow(name), (p) => !!p.onCommit).onCommit(50);
const obsWhy = (nm: string) => `${nm} — 로봇 프로그램이 아직 준비되지 않았습니다 — 잠시 뒤 다시 하세요`;

const PLACES: [string, () => void, string][] = [
  ['설정 › 게임패드의 외부 조종', () => one(mount(() => GamepadPanel({})).tree, (p) => p.nm === '외부 조종 (SLAM·SDK)').right.props.onChange(true), EXT],
  ['조종 창의 외부 조종', () => one(mount(() => ControlPopover({ onClose })).tree, (p) => p.accessibilityLabel === '외부 조종 (SLAM·SDK)').onChange(true), EXT],
  ['상단 바 SLAM 칩', () => press(mount(() => HlcChip()).tree, 'SLAM'), '외부 조종 끄기 — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요'],
  ['SLAM 창 경로 주행 [Stop]', () => {
    const m = mount(() => SlamModal({ onClose }));
    press(m.tree, '경로 주행 · NAVIGATION›');
    m.update();
    press(m.tree, 'Stop');
  }, EXT],
  ['SLAM 지도 [취소]', slamTaskCancel, EXT],
  ['대시보드 Trip A [리셋]', () => one(mount(() => Dashboard()).tree, (p) => p.accessibilityLabel === 'reset trip A').onPress(), 'Trip A 리셋 — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요'],
  ['Vision Walk(걷기 중)', drive(48), cmd('Vision Walk')],
  ['Vision Walk(Eco 중)', drive(51), cmd('Vision Walk')],
  ['명령 선택 › 무게 중심 보정', grid('무게 중심 보정'), cmd('무게 중심 보정')],
  ['명령 선택 › HIGH SPEED', grid('HIGH SPEED'), cmd('HIGH SPEED')],
  ['시스템 종합 상태 › CAN', sig('CAN'), cmd('CAN')],
  ['시스템 종합 상태 › FindPose', sig('FindPose'), cmd('FindPose')],
  ['명령 선택 › 로봇 점검', () => {
    const m = mount(() => MotionGridModal({ onClose, danger: true }));
    press(m.tree, '로봇 점검');
    m.update();
    one(m.tree, (p) => !!p.onConfirm).onConfirm();
  }, cmd('로봇 점검')],
  ['장애물 설정 › 장애물 회피', () => flip(mount(() => ObsAvoidPopover({ onClose })).tree, '장애물 회피', false), cmd('장애물 회피')],
  ['장애물 설정 › 장애물 지도 생성', () => flip(obsRow('MapGenSection'), '장애물 지도 생성', true), obsWhy('장애물 지도 생성')],
  ['장애물 설정 › 회피모드', () => one(obsRow('ObsAvoidModeRow'), (p) => !!p.options).onChange('stop'), obsWhy('회피모드')],
  ['장애물 설정 › 장애물 안전거리', slide('ObsMarginRow'), obsWhy('장애물 안전거리')],
  ['장애물 설정 › 회피 허용 범위', slide('ObsRangeRow'), obsWhy('회피 허용 범위')],
  ['장애물 설정 › 높이 적응', () => flip(obsRow('ObsHeightAdjustRow'), '높이 적응', true), obsWhy('높이 적응')],
  ['장애물 설정 › 높이 마진', slide('ObsHeightMarginRow'), obsWhy('높이 마진')],
  ...['계단 맵 사용', '계단 모서리 회피'].map((nm): [string, () => void, string] =>
    [`주행 창 › ${nm}`, stair(nm), `${nm} — 로봇 프로그램이 아직 준비되지 않았습니다 — 잠시 뒤 다시 하세요`]),
];

describe('로봇이 받지 않은 명령은 까닭을 알린다', () => {
  beforeEach(() => {
    h.told = []; h.sent = []; h.refuse = true;
    useSettings.setState({ accessLevel: 2, visionWalkEnabled: true });
    useRobot.setState({ ip: 'robot', isMine: true, robot: { gait_id: 0, imu: false, can_bus: false, find_pose: false, control_started: false } as never });
    useTelemetry.setState({ robot: { extJoy: true, attached: {}, joints: [], imu: { rpy: [0, 0, 0] }, worldPos: [0, 0, 0] } as never });
    useFeatures.setState({ features: { wheel: true } as never });
  });

  it.each(PLACES)('%s', async (_, tap, want) => {
    tap();
    await flush();
    expect(h.sent).toHaveLength(1);
    expect(h.told).toEqual([[want, 'warn']]);
  });

  it.each(PLACES)('%s — 받으면 조용하다', async (_, tap) => {
    h.refuse = false;
    tap();
    await flush();
    expect(h.sent).toHaveLength(1);
    expect(h.told).toEqual([]);
  });

  it('한 번 누른 것에 딸려 저절로 나가는 명령은 따로 알리지 않는다 — 회피를 켤 때의 높이 적응', async () => {
    flip(mount(() => ObsAvoidPopover({ onClose })).tree, '장애물 회피', true);
    await flush();
    expect(h.sent).toEqual(['/api/motion/command', '/api/vision/obstacle/height_adjust']);
    expect(h.told).toEqual([[cmd('장애물 회피'), 'warn']]);
  });

  it('지도를 끌 때 같이 끄는 회피를 로봇이 받지 않으면 그것도 알린다 — 회피가 켜진 채로 남는다', async () => {
    useSettings.setState({ obsAvoidEnabled: true, obsHeightAdjust: true });
    flip(obsRow('MapGenSection'), '장애물 지도 생성', false);
    await flush();
    expect(h.sent).toEqual(['/api/vision/obstacle/mapping', '/api/motion/command', '/api/vision/obstacle/height_adjust']);
    expect(h.told).toContainEqual([cmd('장애물 회피'), 'warn']);
    expect(h.told).toHaveLength(2);
  });

  it.each(['CAN-BUS', 'HOMING'])('자동 기동 창 › %s — 창이 화면을 채워 아래 알림을 가리니 까닭을 칩 아래에 적고, 다시 눌러 받으면 지운다', async (label) => {
    const m = mount(() => AutoStartSteps());
    const tap = async () => { one(m.tree, (p) => p.s?.label === label).s.onPress(); await flush(); m.update(); };
    await tap();
    expect(text(m.tree)).toContain(cmd(label));
    h.refuse = false;
    await tap();
    expect(h.sent).toHaveLength(2);
    expect(text(m.tree)).not.toContain(label);
  });

  it.each([
    ['손인사', '', '손인사'], ['종료', '', '제스처 종료'], ['상호작용', '하이파이브', '상호작용'], ['상호작용', '악수', '상호작용'],
  ])('제스처 창 › %s %s — 폰에선 창이 아래 알림을 덮으니 까닭을 단추 아래에 적고, 다시 눌러 받으면 지운다', async (label, picked, nm) => {
    useFeatures.setState({ features: {} as never });
    useRobot.setState({ conn: 'connected', robot: { gait_id: 52 } as never });
    const { type: ControlHome } = mount(() => Home()).tree as { type: () => unknown };
    const m = mount(() => ControlHome());
    const tap = async (l: string) => { const b = button(m.tree, l).props; b.onPressIn?.(); b.onPress(); b.onPressOut?.(); await flush(); m.update(); };
    one(m.tree, (p) => !!p.tools).tools.find((x: { key: string }) => x.key === 'gestures').onPress();
    m.update();
    if (picked) { h.refuse = false; await tap(picked); h.refuse = true; }
    await tap(label);
    expect(text(m.tree)).toContain(cmd(nm));
    h.refuse = false;
    await tap(label);
    expect(text(m.tree)).not.toContain(`${nm} — `);
  });
});

describe('장애물 설정 › 높이 적응·높이 마진 줄', () => {
  const rows = (features: object | null) => {
    useFeatures.setState({ features: features as never });
    return findAll(mount(() => ObsAvoidPopover({ onClose })).tree, (x) => /^ObsHeight/.test((x.type as { name?: string }).name ?? '')).length;
  };
  it('로봇이 height_adjust false 로 알릴 때만 둘 다 감춘다 — 칸이 없는 옛 로봇·아직 모름·true 는 그대로', () => {
    expect([{ height_adjust: false }, { height_adjust: true }, {}, null].map(rows)).toEqual([0, 2, 2, 2]);
  });
  it('켜도 SDK·자율주행으로 걸을 때는 안 낮춘다고 스위치 아래에 적는다', () => {
    useFeatures.setState({ features: null });
    expect(text(obsRow('ObsHeightAdjustRow'))).toContain('SDK·자율주행으로 걸을 때는 몸을 낮추지 않고 낮은 천장 앞에서 섭니다');
  });
});

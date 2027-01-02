import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { button, findAll, flush, mount, press, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  any: () => new Proxy({}, { has: () => true, get: (_, k) => (typeof k === 'symbol' || k === 'then' ? undefined : k.startsWith('use') ? () => ({}) : k) }),
  router: { setParams() {} }, rb: { c: () => '' }, hold: { stop() {}, start() {}, settled: async () => {} },
  told: [] as unknown[], sent: [] as number[], refuse: true, wait: 0,
}));
vi.mock('react-native', () => ({
  View: 'View', Text: 'Text', Pressable: 'Pressable', ScrollView: 'ScrollView', Modal: 'Modal', Platform: { OS: 'android', select: () => undefined },
  StyleSheet: { create: (s: unknown) => s }, PanResponder: { create: () => ({ panHandlers: {} }) },
  AppState: { addEventListener: () => ({ remove() {} }) }, useWindowDimensions: () => ({ width: 1280, height: 800 }),
}));
vi.mock('react-native-reanimated', () => ({ default: { View: 'View' }, FadeIn: { duration: () => undefined } }));
vi.mock('react-native-svg', h.any);
vi.mock('expo-router', async () => {
  const { useEffect } = await import('react');
  return { useRouter: () => h.router, useLocalSearchParams: () => ({ sec: 'arm' }), useFocusEffect: (f: () => () => void) => useEffect(f, [f]) };
});
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {}, fonts: {} }) }));
vi.mock('@/rb/theme', () => ({ useRb: () => h.rb }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.told.push(a); } }));
vi.mock('@/lib/commandBus', async (original) => ({
  ...await original<object>(),
  dcCommand: async (_method: string, path: string, body: { user_command: number }) => {
    h.sent.push(body.user_command);
    if (h.wait) await new Promise((r) => setTimeout(r, h.wait));
    if (h.refuse) throw Object.assign(new Error(`${path} → 403 (not owner)`), { status: 403 });
    return {};
  },
  streamerCommand: async () => ({}),
}));
vi.mock('@/lib/connection', () => ({ connection: { sendMotion() {}, setAxes() {} } }));
vi.mock('@/lib/vision', () => ({ visionRequest: { calcDoorPose() {}, calcDoorHandlePose() {} } }));
vi.mock('@/lib/visionSources', () => ({ HANDEYE_STREAM_ID: 99 }));
vi.mock('@/lib/webrtcClient', h.any);
vi.mock('@/lib/resolveEndpoints', h.any);
vi.mock('@/lib/robotTlsPlatform', h.any);
vi.mock('@/store/robots', () => {
  const s = { currentSerial: 'A', switching: false };
  return { useRobots: Object.assign((f: (x: unknown) => unknown) => f(s), { getState: () => s, subscribe: () => () => {} }), useRobotReady: () => true, SIM_SERIAL: '__sim__' };
});
vi.mock('@/store/ptzQc', () => ({ usePtzQc: () => false }));
vi.mock('@/store/inputMode', () => ({ useInputMode: () => 'gamepad', setControlScreenActive() {} }));
vi.mock('@/hooks/useArmHold', () => ({ useArmHold: () => ({ hold: h.hold, error: '' }) }));
vi.mock('@/components/Icon', h.any);
vi.mock('@/components/ui/overlays', () => ({ Popover: 'Popover', Modal: 'Modal', MODAL_ORIENTATIONS: [] }));
vi.mock('@/components/ui/controls', h.any);
vi.mock('@/components/ui/ConfirmModal', h.any);
vi.mock('@/components/panels/settings/common', () => ({ H2: 'H2', Desc: 'Desc', SBtn: 'SBtn', LegibleText: { Provider: 'Provider' } }));
vi.mock('@/components/control/ToolRail', () => ({ dockAnchor: () => ({ left: 0 }) }));
vi.mock('@/components/control/FrontFootPanel', h.any);
vi.mock('@/components/FrontFootRefOverlay', h.any);
vi.mock('@/components/ArmHoldButton', h.any);
vi.mock('@/components/Joystick', h.any);
vi.mock('@/components/CameraView', h.any);
vi.mock('@/components/RobotModel3D', h.any);
vi.mock('@/components/Screen', h.any);
vi.mock('@/components/hub/HubHeader', h.any);
vi.mock('@/components/panels/PowerPanel', h.any);
vi.mock('@/components/panels/AutoSitPanel', h.any);
vi.mock('@/components/panels/VisionPanel', h.any);
vi.mock('@/components/panels/RpcPanel', h.any);
vi.mock('@/components/panels/IniEditorPanel', h.any);
vi.mock('@/components/panels/settings/CalibPanel', h.any);
vi.mock('@/components/panels/settings/CheckPanel', h.any);
vi.mock('@/components/panels/PtzQcPanel', h.any);
vi.mock('@/components/panels/InternetCheckPanel', h.any);

import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import { useTelemetry } from '@/store/telemetry';
import { useFeatures } from '@/store/capability';
import { useDeviceToggles } from '@/store/deviceToggles';
import { ArmPopover } from '@/components/control/ArmPopover';
import { RecoveryPanel } from '@/components/control/RecoveryPanel';
import { ArmHomeZeroModal } from '@/components/ArmHomeZeroModal';
import { ArmDoorPanel } from '@/components/panels/ArmDoorPanel';
import { ArmMotionWorkspace } from '@/components/panels/ArmMotionWorkspace';
import { ArmPanel } from '@/components/panels/ArmPanel';
import { FrontFootWorkspace } from '@/components/panels/FrontFootWorkspace';
import Maintenance from '@/app/maintenance';

const WHY = '제어권이 없습니다 — 상단바에서 제어권을 가져오세요';
const close = () => {};
type Tree = ReturnType<typeof mount>;
type El = ReturnType<typeof findAll>[number];
const one = (tree: unknown, pred: (e: El) => boolean) => findAll(tree, pred)[0];
const child = (tree: unknown, name: string, at = 0) => {
  const e = findAll(tree, (x) => (x.type as { name?: string }).name === name)[at] as { type: (p: object) => unknown; props: object };
  return mount(() => e.type(e.props));
};
const armTab = () => child(mount(Maintenance).tree, 'ArmBody');
const tapJoint = () => {
  const m = child(armTab().tree, 'ArmJointCell');
  one(m.tree, (e) => !!e.props.onPress).props.onPress();
  m.update();
  return m;
};
const door = () => mount(() => ArmDoorPanel({ onExit: close }));
const foot = () => mount(() => FrontFootWorkspace({ onExit: close }));
const footMode = (controlMode: number, active = false) => useTelemetry.setState({ frontFootRef: { active, controlMode } as never });
const toggle = (tree: unknown) => one(tree, (e) => e.type === 'Toggle').props;

beforeEach(() => {
  h.told = []; h.sent = []; h.refuse = true; h.wait = 0;
  vi.spyOn(console, 'warn').mockImplementation(() => {});
  useSettings.setState({ accessLevel: 2 });
  useFeatures.setState({ features: {} as never });
  useDeviceToggles.setState({ doorHandleType: 1, doorHingeSide: 1, doorOpenType: 1 });
  useRobot.setState({ ip: 'robot', conn: 'connected', owner: '', isMine: true, robot: { gait_id: 52 } as never });
  useTelemetry.setState({
    pdu: { fetAdd: true } as never, doorPose: [1, 0, 0, 1, 0, 0], doorHandlePose: [1, 0, 0, 1, 0, 0],
    robot: { attached: { arm: true }, jointCount: 19, joints: Array.from({ length: 19 }, () => ({ connected: true, locked: true, position: 0 })),
      armStat: { conStart: true, lockPosition: false, manualControl: true, missionType: 20 } } as never,
  });
  footMode(1);
});

const NOTICES: [string, () => void, string][] = [
  ['정비 › 팔 [▶ Auto Start ARM]', () => press(armTab().tree, '▶ Auto Start ARM'), '▶ Auto Start ARM'],
  ['정비 › 팔 [CAN 체크]', () => press(armTab().tree, 'CAN 체크'), 'CAN 체크'],
  ['정비 › 팔 [브레이크 해제]', () => press(armTab().tree, '브레이크 해제'), '브레이크 해제'],
  ['정비 › 팔 [제어 시작]', () => press(armTab().tree, '제어 시작'), '제어 시작'],
  ['정비 › 팔 정적 자세 [Ready]', () => press(armTab().tree, 'Ready'), 'Ready'],
  ['정비 › 팔 [자유 관절 모드]', () => press(armTab().tree, '자유 관절 모드'), '자유 관절 모드'],
  ['정비 › 팔 관절 카드(잠금 풀기)', () => { const m = tapJoint(); one(m.tree, (e) => !!e.props.onConfirm).props.onConfirm(); }, 'J12 M0Y'],
  ['문 열기 [종료 (팔 접기)]', () => press(door().tree, '종료 (팔 접기)'), '종료 (팔 접기)'],
  ['문 열기 [탐색 자세] — 명령 둘, 알림 하나', () => press(door().tree, '탐색 자세'), '탐색 자세'],
  ['문 열기 [보행 자세]', () => press(door().tree, '보행 자세'), '보행 자세'],
  ['문 열기 손잡이 십자의 ✓', () => {
    const m = door();
    press(m.tree, '손잡이 지정');
    m.update();
    one(m.tree, (e) => !!e.props.onConfirm).props.onConfirm();
  }, '손잡이 지정'],
  ['문 열기 [자동 도킹]', () => press(door().tree, '자동 도킹'), '자동 도킹'],
  ['문 열기 [접근]', () => press(door().tree, '접근'), '접근'],
  ['문 열기 [잡기]', () => press(door().tree, '잡기'), '잡기'],
  ['문 열기 [열기] — 명령 둘, 알림 하나', () => one(door().tree, (e) => e.props.label === '열기').props.onPress(), '열기'],
  ['문 열기 [완료]', () => press(door().tree, '완료'), '완료'],
  ['앞발 조작 [정밀 제어 모드]', () => toggle(foot().tree).onChange(true), '정밀 제어 모드'],
  ['앞발 조작 [앞발 관절 제어]', () => press(foot().tree, '앞발 관절 제어'), '앞발 관절 제어'],
  ['앞발 조작 [기본 제어로 복귀]', () => { footMode(4); press(foot().tree, '기본 제어로 복귀'); }, '기본 제어로 복귀'],
];

const WINDOWS: [string, () => Tree, (tree: unknown) => void, string][] = [
  ['팔 조작 창 [Ready]', () => mount(() => ArmPopover({ onClose: close })), (t) => press(t, 'Ready'), WHY],
  ['팔 조작 패널 정적 자세 [Ready]', () => mount(() => ArmPanel({})), (t) => press(t, 'Ready'), WHY],
  ['팔 조작 패널 [초기 위치 (Reset)]', () => mount(() => ArmPanel({})), (t) => press(t, '초기 위치 (Reset)'), WHY],
  ['팔 모션 [접기 (Folding)]', () => mount(() => ArmMotionWorkspace({ onExit: close })), (t) => press(t, '접기 (Folding)'), WHY],
  ['문 열기 › 미세 조절 [X +]', door, (t) => press(t, 'X +'), `X + — ${WHY}`],
  ['문 열기 › 미세 조절 [Yaw −]', door, (t) => press(t, 'Yaw −'), `Yaw − — ${WHY}`],
  ['수동 복구 [오류 초기화]', () => mount(RecoveryPanel), (t) => press(t, '오류 초기화'), `오류 초기화 — ${WHY}`],
  ['수동 복구 [Auto Recovery]', () => mount(RecoveryPanel), (t) => one(t, (e) => e.props.label === 'Auto Recovery').props.onFire(), `Auto Recovery — ${WHY}`],
  ['수동 복구 관절 카드(잠금)', () => mount(RecoveryPanel), (t) => (child(child(t, 'LegCard').tree, 'JointCell').tree as El).props.onPress(), `J9 Roll — ${WHY}`],
];

describe('팔·앞발·수동 복구 화면에서 한 번 누른 명령을 로봇이 받지 않으면', () => {
  it.each(NOTICES)('%s — 아래 알림으로 까닭을 알린다', async (_, tap, nm) => {
    tap();
    await flush();
    expect(h.sent.length).toBeGreaterThan(0);
    expect(h.told).toEqual([[`${nm} — ${WHY}`, 'warn']]);
  });

  it.each(NOTICES)('%s — 받으면 조용하다', async (_, tap) => {
    h.refuse = false;
    tap();
    await flush();
    expect(h.sent.length).toBeGreaterThan(0);
    expect(h.told).toEqual([]);
  });

  it.each(WINDOWS)('%s — 화면 안에 적고, 다시 눌러 받으면 지운다', async (_, open, tap, want) => {
    const m = open();
    const go = async () => { tap(m.tree); await flush(); m.update(); };
    await go();
    expect(text(m.tree)).toContain(want);
    expect(h.told).toEqual([]);
    h.refuse = false;
    await go();
    expect(h.sent).toHaveLength(2);
    expect(text(m.tree)).not.toContain(WHY);
  });

  it('팔 모션 — 준비 자세를 로봇이 받지 않았으면 나머지 모션을 열지 않는다', async () => {
    const m = mount(() => ArmMotionWorkspace({ onExit: close }));
    const go = async () => { press(m.tree, '준비 자세 (Ready)'); await flush(); m.update(); };
    await go();
    expect(text(m.tree)).toContain(WHY);
    expect(button(m.tree, 'Greeting').props.disabled).toBe(true);
    h.refuse = false;
    await go();
    expect(button(m.tree, 'Greeting').props.disabled).toBe(false);
  });

  it('팔 모션 — 답을 기다리는 사이 팔 제어가 풀렸으면, 늦게 온 답이 나머지 모션을 열지 않는다', async () => {
    h.refuse = false; h.wait = 5;
    const m = mount(() => ArmMotionWorkspace({ onExit: close }));
    const armOn = (conStart: boolean) => {
      useTelemetry.setState((s) => ({ robot: { ...s.robot, armStat: { ...s.robot!.armStat, conStart } } as never }));
      m.update();
    };
    press(m.tree, '준비 자세 (Ready)');
    armOn(false);
    await new Promise((r) => setTimeout(r, 20));
    m.update();
    armOn(true);
    expect(button(m.tree, 'Greeting').props.disabled).toBe(true);
  });

  it('앞발 조작 — 발을 바꾼 뒤 저절로 다시 켜는 정밀 제어는 거절돼도 알리지 않는다', async () => {
    footMode(3, true);
    const m = foot();
    one(m.tree, (e) => e.type === 'Segmented').props.onChange('FL');
    m.update();
    useRobot.setState({ robot: { gait_id: 53 } as never });
    m.update();
    await flush();
    expect(h.sent).toEqual([134]);
    expect(h.told).toEqual([]);
  });

  it('수동 복구 — 관절을 미는 버튼은 누르는 동안 되풀이하니 알리지 않는다', async () => {
    const m = mount(RecoveryPanel);
    const plus = findAll(child(child(m.tree, 'LegCard').tree, 'JointCell').tree, (e) => !!e.props.onPressIn)[1].props;
    plus.onPressIn(); plus.onPressOut();
    await flush();
    m.update();
    expect(h.sent).toEqual([110, 110]);
    expect(text(m.tree)).not.toContain(WHY);
    expect(h.told).toEqual([]);
  });
});

it.each([['rb1', ['CAN 체크', '브레이크 해제']], ['rba1', ['CAN 체크', '팔 기동']]])('정비 › 팔 — %s 팔의 단추 이름은 하는 일 그대로', async (arm, names) => {
  useFeatures.setState({ features: { arm } as never });
  h.refuse = false;
  names.forEach((nm) => press(armTab().tree, nm));
  await flush();
  expect(h.sent).toEqual([800, 801]);
});

describe('정비 › 팔 관절 카드', () => {
  const ask = (m: Tree) => one(m.tree, (e) => !!e.props.onConfirm)?.props;

  it('잠긴 관절을 누르면 묻기만 하고, [풀기]를 눌러야 나간다', async () => {
    const m = tapJoint();
    expect(ask(m)?.title).toBe('J12 M0Y 잠금을 풀까요?');
    expect(h.sent).toEqual([]);
    ask(m).onConfirm();
    m.update();
    await flush();
    expect(h.sent).toEqual([400]);
    expect(ask(m)).toBeUndefined();
  });

  it('취소하면 아무것도 안 나간다', async () => {
    const m = tapJoint();
    ask(m).onClose();
    m.update();
    await flush();
    expect(h.sent).toEqual([]);
    expect(ask(m)).toBeUndefined();
  });

  it('풀린 관절을 다시 잠그는 것은 묻지 않는다', async () => {
    useTelemetry.setState((s) => ({ robot: { ...s.robot, joints: s.robot!.joints!.map((j) => ({ ...j, locked: false })) } as never }));
    const m = tapJoint();
    await flush();
    expect(ask(m)).toBeUndefined();
    expect(h.sent).toEqual([400]);
  });
});

describe('로봇팔 관절 영점 — 되돌릴 수 없는 저장이라, 로봇이 받지 않은 것을 저장했다고 하지 않는다', () => {
  beforeEach(() => { vi.useFakeTimers(); });
  afterEach(() => { vi.useRealTimers(); });
  const open = () => {
    const m = mount(() => ArmHomeZeroModal({ onClose: close }));
    one(m.tree, (e) => e.props.accessibilityLabel === 'M0Y J1').props.onPress();
    m.update();
    const wait = async (ms: number) => { await vi.advanceTimersByTimeAsync(ms); m.update(); };
    const save = (ms = 0) => { press(m.tree, 'M0Y 영점 저장'); return wait(ms); };
    const seen = () => text(m.tree) + findAll(m.tree, (e) => (e.type as { name?: string }).name === 'Notice').map((e) => e.props.text).join('\n');
    return { save, wait, seen };
  };

  it('거절하면 까닭을 적고 바로 다시 누를 수 있다. 시간이 지나도 "저장함" 이 되지 않는다', async () => {
    const { save, wait, seen } = open();
    await save();
    expect(seen()).toContain(`M0Y — ${WHY}`);
    expect(seen()).not.toContain('진행 중…');
    await wait(20000);
    expect(seen()).not.toContain('저장함');
    h.refuse = false;
    await save(20000);
    expect(seen()).not.toContain(WHY);
    expect(seen()).toContain('저장함');
  });

  it('RBA-1 은 1.5초면 "저장함" 이 되는데 답은 8초까지 걸린다 — 늦게라도 실패하면 거둔다', async () => {
    useFeatures.setState({ features: { arm: 'rba1' } as never });
    h.wait = 8000;
    const { save, wait, seen } = open();
    await save(2000);
    expect(seen()).toContain('저장함');
    await wait(7000);
    expect(seen()).not.toContain('저장함');
    expect(seen()).toContain(`M0Y — ${WHY}`);
  });
});

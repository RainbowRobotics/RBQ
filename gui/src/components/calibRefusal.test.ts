import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, press, text } from '@/testing/miniReact';

const h = vi.hoisted(() => {
  const M = process.getBuiltinModule('module') as unknown as { _load: (id: string, ...a: unknown[]) => unknown };
  const load = M._load;
  M._load = (id, ...a) => (id.endsWith('.png') ? 1 : load(id, ...a));
  return {
    any: () => new Proxy({}, { has: () => true, get: (_, k) => (typeof k === 'symbol' || k === 'then' ? undefined : k) }),
    told: [] as unknown[], reply: 'refuse' as 'refuse' | 'none' | 'ok',
  };
});
vi.mock('react-native', () => {
  const run = () => ({ start() {}, stop() {} });
  return {
    View: 'View', Text: 'Text', Image: 'Image', Platform: { OS: 'android' }, useWindowDimensions: () => ({ width: 1280, height: 800 }),
    StyleSheet: { create: (s: unknown) => s },
    Animated: { View: 'View', Value: class {}, createAnimatedComponent: (c: unknown) => c, timing: run, loop: run, sequence: run },
  };
});
vi.mock('react-native-svg', h.any);
vi.mock('expo-linear-gradient', h.any);
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {}, fonts: {} }) }));
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.told.push(a); } }));
vi.mock('@/lib/commandBus', async (original) => ({
  ...await original<object>(),
  dcCommand: async (_method: string, path: string) => {
    if (h.reply === 'refuse') throw Object.assign(new Error(`${path} → 403 (not owner)`), { status: 403 });
    if (h.reply === 'none') { await new Promise((r) => setTimeout(r, 8000)); throw Object.assign(new Error(`${path} — command 응답 없음(8s)`), { status: 0 }); }
    return {};
  },
}));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/store/robots', () => {
  const s = { currentSerial: 'A', switching: false };
  return { useRobots: Object.assign((f: (x: unknown) => unknown) => f(s), { getState: () => s, subscribe: () => () => {} }), useRobotReady: () => true, SIM_SERIAL: '__sim__' };
});
vi.mock('@/lib/robotTlsPlatform', h.any);
vi.mock('@/rb/components/common/Tooltip', h.any);
vi.mock('@/components/anim', h.any);
vi.mock('@/components/Icon', h.any);
vi.mock('@/components/ui/overlays', h.any);
vi.mock('@/components/ui/ConfirmModal', h.any);
vi.mock('@/components/CalibFixButton', h.any);
vi.mock('@/components/ImuNullModal', h.any);
vi.mock('@/components/BubbleLevel', h.any);
vi.mock('@/components/LegHomeCalibration', h.any);
vi.mock('@/components/VisualCheckModal', h.any);
vi.mock('@/components/CameraCheckModals', h.any);
vi.mock('@/components/panels/settings/common', () => ({ H2: 'H2', Desc: 'Desc', LegibleText: { Provider: 'Provider' } }));

import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';
import { DQ_CHECK } from '@/types/robot';
import { AccCalibModal } from '@/components/AccCalibModal';
import { GyroBiasModal } from '@/components/GyroBiasModal';
import { ZmpCalibModal } from '@/components/ZmpCalibModal';
import { CheckPanel } from '@/components/panels/settings/CheckPanel';

const WHY = '제어권이 없습니다 — 상단바에서 제어권을 가져오세요';
const onClose = () => {};
const card = (stage: string, start: string) => () => {
  const el = findAll(mount(CheckPanel).tree, (e) => (e.type as { name?: string }).name === stage)[0] as { type: (p: object) => unknown };
  let req!: { run: () => void };
  const m = mount(() => el.type({ request: (r: typeof req) => { req = r; } }));
  press(m.tree, start);
  req.run();
  return m;
};
const dqCard = card('DqStage', '캘리브레이션 시작');

const PLACES: [string, () => ReturnType<typeof mount>][] = [
  ['무게 중심 보정 창', () => mount(() => ZmpCalibModal({ onClose }))],
  ['자이로 바이어스 보정 창', () => mount(() => GyroBiasModal({ onClose }))],
  ['가속도계 보정 창', () => mount(() => AccCalibModal({ onClose }))],
  ['점검 ② 모터 캘리브레이션 상태', dqCard],
  ['점검 ④ 관절 통신 상태', card('CommStage', '측정')],
  ['점검 ⑤ 제자리 걸음', card('DriftStage', '측정')],
];
const later = async (m: ReturnType<typeof mount>, ms = 0) => { await vi.advanceTimersByTimeAsync(ms); m.update(); return text(m.tree); };

beforeEach(() => {
  vi.useFakeTimers();
  h.told = []; h.reply = 'refuse';
  useRobot.setState({ ip: 'robot', conn: 'connected', robot: {} as never });
  useTelemetry.setState({ robot: { isStanding: true, isFall: false, gaitId: 1, imu: {} } as never });
});
afterEach(() => { useRobot.setState({ ip: 'other' }); vi.useRealTimers(); });

describe('보정·점검 명령을 로봇이 받지 않으면', () => {
  it.each(PLACES)('%s — 바로 그 까닭을 적고, 기한이 지나도 응답 없음이라고 하지 않는다', async (_, open) => {
    const m = open();
    expect(await later(m)).toContain(WHY);
    const end = await later(m, 9000);
    expect(end).toContain(WHY);
    expect(end).not.toContain('응답하지 않습니다');
    m.unmount();
  });

  it.each(PLACES)('%s — 답이 아예 없으면 지금처럼 응답 없음', async (_, open) => {
    h.reply = 'none';
    const m = open();
    const end = await later(m, 9000);
    expect(end).toContain('로봇이 응답하지 않습니다');
    expect(end).not.toContain('/api/');
    m.unmount();
  });

  const dialog = (tree: unknown) => findAll(tree, (e) => e.type === 'ConfirmModal')[0].props;
  it.each<[string, (tree: unknown) => void]>([
    ['중지', (tree) => press(tree, '중지')],
    ['다시 캘리브레이션', (tree) => dialog(tree).onConfirm()],
    ['건너뛰기', (tree) => dialog(tree).onClose()],
  ])('점검 ② 도는 중 [%s]', async (_, tap) => {
    h.reply = 'ok';
    const m = dqCard();
    const twelve = (v: number) => Array(12).fill(v);
    useRobot.setState({ robot: { dq_check: {
      run: 1, state: DQ_CHECK.running, reason: 0, percent: 40, leg: 1, ask_joint: 4, ask_left: 25, ask_aligned: 0, limit_deg: 6,
      result: twelve(3), err_deg: twelve(0), step_result: [twelve(0), twelve(0), twelve(0)], step_err_deg: [twelve(0), twelve(0), twelve(0)],
    } } as never });
    await later(m);
    expect(h.told).toEqual([]);
    h.reply = 'refuse';
    tap(m.tree);
    await later(m);
    expect(h.told).toEqual([[`모터 캘리브레이션 상태 — ${WHY}`, 'warn']]);
    m.unmount();
  });
});

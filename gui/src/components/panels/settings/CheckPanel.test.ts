import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, press, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])) }));
vi.mock('react-native', () => ({ ...h.stub('View', 'Text'), StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/rb/components/common/Tooltip', () => h.stub('Tooltip'));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/ui/ConfirmModal', () => h.stub('ConfirmModal'));
vi.mock('@/components/CalibFixButton', () => h.stub('CalibFixButton'));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));
vi.mock('@/components/AccCalibModal', () => h.stub('AccCalibModal'));
vi.mock('@/components/GyroBiasModal', () => h.stub('GyroBiasModal', 'GyroCalibHint'));
vi.mock('@/components/ImuNullModal', () => h.stub('ImuNullModal'));
vi.mock('@/components/BubbleLevel', () => h.stub('ImuLevelHint'));
vi.mock('@/components/SitRobotHint', () => h.stub('SitRobotHint'));
vi.mock('@/components/LegHomeCalibration', () => h.stub('LegHomeSetFlow'));
vi.mock('@/components/VisualCheckModal', () => h.stub('VisualCheckModal'));
vi.mock('@/components/ZmpCalibModal', () => h.stub('ZmpCalibModal'));
vi.mock('@/components/CameraCheckModals', () => h.stub('CameraBasicCheckModal', 'DepthOnChipModal', 'DepthExtrinsicModal', 'UxTables', 'SimFakeNote'));
vi.mock('./common', () => ({ ...h.stub('H2', 'Desc'), LegibleText: { Provider: 'LegibleText' } }));
vi.mock('@/lib/commissioning', () => ({}));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/store/capability', () => ({ useFeatureWheel: () => false }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f({ robot: { isStanding: true } }) }));
vi.mock('@/store/robot', async () => ({ useRobot: (await import('zustand')).create(() => ({ ip: '192.168.0.10', robot: undefined })) }));
vi.mock('@/store/robots', async () => ({ SIM_SERIAL: 'sim', useRobots: (await import('zustand')).create(() => ({ currentSerial: 'A' })) }));
vi.mock('@/lib/rest', async () => {
  const { streamerCommand } = await import('@/lib/commandBus');
  const depth = (m: string) => streamerCommand(m, '/api/hal/camera_check/depth').then((r) => r.depth_check);
  const ux = (m: string) => streamerCommand(m, '/api/hal/camera_check/user_extrinsic').then((r) => r.user_extrinsic);
  const stream = (m: string) => streamerCommand(m, '/api/hal/camera_check/stream').then((r) => r.camera_check);
  return { rest: {}, restErrorText: (e: Error) => e.message, actions: {
    cameraCheckStart: () => stream('POST'), cameraCheckGet: () => stream('GET'),
    cameraDepthGet: () => depth('GET'), cameraDepthPost: () => depth('POST'), cameraUserExtrinsicGet: () => ux('GET'), cameraUserExtrinsicPost: () => ux('POST'),
  } };
});

import { useRobots } from '@/store/robots';
import { setStreamerCommandSender } from '@/lib/commandBus';
import { CheckPanel } from './CheckPanel';

const result = (fill: number, state = 'idle') => ({
  state, action: 'measure', sensors: [{ id: 0, result: 'ok', occ: '', measured: { frames: 30, fill_rate: fill, subpixel_rms: 0.05, plane_rms_mm: 1, distance_mm: 480 }, after: null }],
});
let asked = 0;
let reply: () => Promise<unknown>;
const attach = (left: unknown) => {
  reply = async () => left;
  setStreamerCommandSender(async () => { asked++; const r = await reply(); return { camera_check: r, depth_check: r, user_extrinsic: r }; });
};
const detach = () => setStreamerCommandSender(null);
const later = (ms = 0) => vi.advanceTimersByTimeAsync(ms);

const open = async (modal: string) => {
  const panel = mount(CheckPanel);
  const el = findAll(panel.tree, (e) => e.props.stage?.modal === modal)[0] as { type: (p: unknown) => unknown; props: unknown };
  panel.unmount();
  const m = mount(() => el.type(el.props));
  await later();
  return {
    shown: () => { m.update(); return findAll(m.tree, () => true).map((e) => e.props.check ?? e.props.depth ?? e.props.ux).find(Boolean); },
    measure: async () => { m.update(); press(m.tree, '측정'); await later(); },
    said: () => { m.update(); return text(m.tree); },
    close: m.unmount,
  };
};

beforeEach(() => { vi.useFakeTimers(); asked = 0; });
afterEach(async () => { useRobots.setState({ currentSerial: 'A' }); detach(); await later(5000); vi.useRealTimers(); });

describe.each([['② depth 카메라 품질', 'onchip'], ['③ depth 카메라 위치 정합', 'extrinsic']])('카메라 점검 %s', (_n, modal) => {
  it('로봇을 바꾸면 앞 로봇의 결과를 비우고, 새 로봇의 영상 서버가 붙으면 그 로봇의 결과를 보인다', async () => {
    attach(result(99));
    let card = await open(modal);
    expect(card.shown()).toEqual(result(99));
    useRobots.setState({ currentSerial: 'B' }); detach();
    expect(card.shown()).toBeUndefined();
    card.close();
    card = await open(modal);
    expect(card.shown()).toBeUndefined();
    attach(result(50)); await later();
    expect(card.shown()).toEqual(result(50));
    card.close();
    asked = 0;
    attach(result(50)); await later();
    expect(asked).toBe(0);
  });

  it('재는 도중에 로봇을 바꾸면 늦게 온 앞 로봇의 답을 쓰지 않고 받아 오기를 멈춘다', async () => {
    attach(result(99));
    const card = await open(modal);
    reply = async () => result(0, 'running');
    await card.measure();
    expect(card.shown()).toEqual(result(0, 'running'));
    let answer!: (r: unknown) => void;
    reply = () => new Promise((r) => { answer = r; });
    await later(1000);
    useRobots.setState({ currentSerial: 'B' });
    asked = 0;
    answer(result(99)); await later(5000);
    expect(card.shown()).toBeUndefined();
    expect(asked).toBe(0);
    card.close();
  });
});

describe('카메라 점검 ① 시야 · FPS — [측정]을 누르고 시작 답을 기다리는 사이', () => {
  type Settle = { ok: (r: unknown) => void; no: (e: Error) => void };
  const waiting = async () => {
    let settle!: Settle;
    attach(null);
    const card = await open('basic');
    reply = () => new Promise((ok, no) => { settle = { ok, no }; });
    await card.measure();
    return { card, settle };
  };
  const dropped = new Error('스트리머 연결 해제');
  const started = { state: 'running', duration_s: 10, elapsed_s: 0, started_at: null, error: null, sensors: [] };

  it.each<[string, (s: Settle) => void]>([
    ['연결이 갈리며 난 오류', (s) => s.no(dropped)],
    ['늦게 온 시작 답', (s) => s.ok(started)],
  ])('로봇을 바꾸면 새 로봇 칸에 쓰지 않는다 — 앞 로봇의 %s', async (_, end) => {
    const { card, settle } = await waiting();
    useRobots.setState({ currentSerial: 'B' });
    asked = 0;
    end(settle); await later();
    expect(card.shown()).toBeUndefined();
    expect(card.said()).toContain('카메라 6개의 FPS 를 10초 동안 잽니다');
    await later(5000);
    expect(asked).toBe(0);
    card.close();
  });

  it('로봇이 그대로면 시작하지 못한 까닭을 보인다', async () => {
    const { card, settle } = await waiting();
    settle.no(dropped); await later();
    expect(card.said()).toContain('스트리머 연결 해제');
    card.close();
  });
});

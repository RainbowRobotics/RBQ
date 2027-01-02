import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({ reply: 202, sink: null as null | { state: (s: unknown) => void }, sent: [] as string[], took: [] as string[] }));
vi.mock('./rtcPeer', () => ({}));
vi.mock('./auth', () => ({ robotAuth: {} }));
vi.mock('./endpoints', () => ({ slamnavBase: () => '' }));
vi.mock('./demoFlag', () => ({ isDemo: () => true }));
vi.mock('./remoteIce', () => ({}));
vi.mock('@/lib/installId', () => ({ installId: () => 'x', installIdReady: Promise.resolve() }));
vi.mock('./robotTunnel', () => ({}));
vi.mock('./rest', () => ({ actions: { gamepadExternal: async (_ip: string, on: boolean) => { h.took.push(`외부 제어 ${on}`); } } }));
vi.mock('./connection', () => ({ connection: { sendMotion: (cmd: string) => { h.took.push(cmd); } } }));
vi.mock('./simEngine', () => ({ simEngine: { active: false } }));
vi.mock('./i18n', () => ({ t: (s: string) => s }));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ conn: 'connected', ip: 'r', robot: { gait_id: 1 } }), subscribe: () => () => {} } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({}) } }));
vi.mock('@/store/robotSwitch', () => ({ onRobotSwitch: () => {} }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => false, demoMode: { driver: { slam: {
  start: (sink: typeof h.sink) => { h.sink = sink; }, stop: () => { h.sink = null; }, pathJson: () => ({}), topoJson: () => ({}),
  command: (path: string, body: { node?: string }) => {
    h.sent.push(`${path} ${body.node ?? ''}`.trim());
    return { status: h.reply, body: h.reply < 300 ? {} : { error: 'map not loaded' } };
  } } } } }));

import { mount } from '@/testing/miniReact';
import { slamCmd, slamStart, useSlamnav, useSlamnavSession } from './slamnav';
import { slamGoTo } from './slamEdit';
import { parseSlamnavState } from './slamnavWire';

type Frame = { busy?: boolean; ctrl?: string; path?: boolean; fsm?: string; goal?: string; tasking?: boolean; schedule?: boolean };
const state = (o: Frame = {}) => h.sink?.state(parseSlamnavState(JSON.stringify({
  busy: !!o.busy,
  ctrl: { state: o.ctrl ?? 'stop', fsm: o.fsm ?? 'AUTO_FSM_FIRST_ALIGN', goal: o.goal ?? '', localPath: (o.path ?? o.ctrl === 'move') ? [[1, 0, 0, 0]] : [] },
  flags: { tasking: !!o.tasking, scheduleRunning: !!o.schedule },
})));
const frames = async (n: number, o?: Frame) => { for (let i = 0; i < n; i++) { await vi.advanceTimersByTimeAsync(100); state(o); } };
const planning: Frame = { ctrl: 'move', path: false };
const failed: Frame = { fsm: 'AUTO_FSM_FAILED' };
const started = vi.fn();

beforeEach(() => { vi.useFakeTimers(); h.reply = 202; h.sent = []; h.took = []; started.mockClear(); useSlamnav.setState({ lastError: undefined }); });
afterEach(async () => { await vi.advanceTimersByTimeAsync(10_000); vi.useRealTimers(); });

it('받았다고 답한 뒤 가지 않으면(지도 없음 등) 부르지 않고 이유를 남긴다', async () => {
  const p = slamStart('/api/route/start', started);
  for (let i = 0; i < 35; i++) { await vi.advanceTimersByTimeAsync(100); state(); }
  expect(await p).toBe(false);
  expect(started).not.toHaveBeenCalled();
  expect(useSlamnav.getState().lastError?.path).toBe('/api/route/start');
});

it('가기 시작하면 한 번 부른다', async () => {
  const p = slamStart('/api/route/start', started);
  await vi.advanceTimersByTimeAsync(100); state();
  expect(started).not.toHaveBeenCalled();
  state({ ctrl: 'move' }); state({ ctrl: 'move' });
  expect(await p).toBe(true);
  expect(started).toHaveBeenCalledTimes(1);
});

it('준비가 오래 걸리면(주석 모드에서 지도를 다시 읽는 몇 초) 기다린다', async () => {
  const p = slamStart('/api/task/start', started);
  for (let i = 0; i < 80; i++) { await vi.advanceTimersByTimeAsync(100); state({ busy: true }); }
  state({ tasking: true });
  expect(await p).toBe(true);
  expect(started).toHaveBeenCalledTimes(1);
});

it('기다리는 사이 정지를 누르면 부르지 않는다', async () => {
  const p = slamStart('/api/route/start', started);
  await vi.advanceTimersByTimeAsync(100); state();
  await slamCmd('/api/estop');
  state({ ctrl: 'move' });
  expect(await p).toBe(false);
  expect(started).not.toHaveBeenCalled();
});

it('멈춘 채 Pause 만 눌려 있는 상태는 가는 것으로 치지 않는다', async () => {
  const p = slamStart('/api/route/start', started);
  for (let i = 0; i < 35; i++) { await vi.advanceTimersByTimeAsync(100); state({ ctrl: 'pause' }); }
  expect(await p).toBe(false);
  expect(started).not.toHaveBeenCalled();
});

it('거절(409)이면 바로 끝난다', async () => {
  h.reply = 409;
  expect(await slamStart('/api/route/start', started)).toBe(false);
  expect(started).not.toHaveBeenCalled();
  expect(useSlamnav.getState().lastError?.error).toBe('불러온 지도가 없습니다 — 먼저 지도를 불러오세요');
});

it('길을 찾는 동안 뜬 move 는 가는 것으로 치지 않는다 — 못 찾으면 그대로 끝난다', async () => {
  const p = slamStart('/api/route/start', started);
  await frames(2, planning);
  await frames(35, failed);
  expect(await p).toBe(false);
  expect(started).not.toHaveBeenCalled();
  expect(useSlamnav.getState().lastError?.path).toBe('/api/route/start');
});

it('길 찾기가 3초를 넘겨도 기다렸다가, 길이 나오면 부른다', async () => {
  const p = slamStart('/api/route/start', started);
  await frames(50, planning);
  expect(started).not.toHaveBeenCalled();
  state({ ctrl: 'move' });
  expect(await p).toBe(true);
  expect(started).toHaveBeenCalledTimes(1);
});

it('켜져 있던 일정은 미션이 시작된 증거가 아니다 — 일정을 켜는 것은 route/start 뿐이다', async () => {
  const p = slamStart('/api/task/start', started);
  await frames(35, { schedule: true });
  expect(await p).toBe(false);
  expect(started).not.toHaveBeenCalled();
  const q = slamStart('/api/route/start', started);
  await frames(1, { schedule: true });
  expect(await q).toBe(true);
});

describe('여기로 가기', () => {
  let screen: ReturnType<typeof mount>;
  beforeEach(() => { screen = mount(() => useSlamnavSession(true)); });
  afterEach(() => screen.unmount());

  it.each([
    ['길이 이어지지 않은 노드면', [{ ...planning, goal: 'N_0007' }, failed]],
    ['이미 그 자리에 서 있으면', [{ fsm: 'AUTO_FSM_COMPLETE' }]],
  ])('%s 외부 제어로 넘기지도 걷지도 않고 이유를 남긴다', async (_n, seen) => {
    const p = slamGoTo('N_0007');
    for (const o of seen) await frames(1, o);
    await frames(35, seen[seen.length - 1]);
    await p;
    expect(h.sent).toEqual(['/api/drive/goal N_0007']);
    expect(h.took).toEqual([]);
    expect(useSlamnav.getState().lastError).toMatchObject({ path: '/api/drive/goal', error: '로봇이 주행을 시작하지 않았습니다 — 지도와 경로를 확인하세요' });
  });

  it.each([
    ['길이 나오면', {}],
    ['제자리에서 방향만 맞추면', { path: false, fsm: 'AUTO_FSM_DRIVING' }],
  ])('%s 외부 제어로 넘기고 서 있으면 걷는다', async (_n, o) => {
    const p = slamGoTo('N_0007');
    await frames(1, { ...planning, goal: 'N_0007' });
    expect(h.took).toEqual([]);
    await frames(1, { ctrl: 'move', goal: 'N_0007', ...o });
    await p;
    expect(h.took).toEqual(['외부 제어 true', 'walk']);
    expect(useSlamnav.getState().lastError).toBeUndefined();
  });

  it('가던 곳으로 가던 상태가 늦게 와도 새 목표로 간 것으로 치지 않는다', async () => {
    const p = slamGoTo('N_0007');
    await frames(2, { ctrl: 'move', goal: 'N_0001' });
    await frames(35, failed);
    await p;
    expect(h.took).toEqual([]);
    expect(useSlamnav.getState().lastError?.path).toBe('/api/drive/goal');
  });
});

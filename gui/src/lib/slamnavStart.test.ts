import { afterEach, beforeEach, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({ reply: 202, sink: null as null | { state: (s: unknown) => void } }));
vi.mock('./rtcPeer', () => ({}));
vi.mock('./auth', () => ({ robotAuth: {} }));
vi.mock('./endpoints', () => ({ slamnavBase: () => '' }));
vi.mock('./demoFlag', () => ({ isDemo: () => true }));
vi.mock('./remoteIce', () => ({}));
vi.mock('@/lib/installId', () => ({ installId: () => 'x', installIdReady: Promise.resolve() }));
vi.mock('./robotTunnel', () => ({}));
vi.mock('./rest', () => ({}));
vi.mock('./connection', () => ({ connection: {} }));
vi.mock('./simEngine', () => ({ simEngine: { active: false } }));
vi.mock('./i18n', () => ({ t: (s: string) => s }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ conn: 'connected', ip: 'r' }), subscribe: () => () => {} } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({}) } }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => false, demoMode: { driver: { slam: {
  start: (sink: typeof h.sink) => { h.sink = sink; }, stop: () => { h.sink = null; }, pathJson: () => ({}), topoJson: () => ({}),
  command: () => ({ status: h.reply, body: h.reply < 300 ? {} : { error: 'map not loaded' } }) } } } }));

import { slamCmd, slamStart, useSlamnav } from './slamnav';
import { parseSlamnavState } from './slamnavWire';

const state = (o: { busy?: boolean; ctrl?: string; tasking?: boolean } = {}) =>
  h.sink?.state(parseSlamnavState(JSON.stringify({ busy: !!o.busy, ctrl: { state: o.ctrl ?? 'stop' }, flags: { tasking: !!o.tasking } })));
const started = vi.fn();

beforeEach(() => { vi.useFakeTimers(); h.reply = 202; started.mockClear(); useSlamnav.setState({ lastError: undefined }); });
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
  expect(useSlamnav.getState().lastError?.error).toBe('map not loaded');
});

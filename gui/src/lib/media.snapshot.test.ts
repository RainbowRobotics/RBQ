import { afterEach, beforeEach, expect, it, vi } from 'vitest';
const bot = vi.hoisted(() => ({ files: [] as string[], saves: true, listFails: false }));
vi.mock('@/lib/rest', () => ({ rest: {
  mediaList: async () => { if (bot.listFails) throw new Error('HTTP 0'); return { files: bot.files.map((path, i) => ({ path, mtime: i, size: 1 })) }; },
  snapshotSave: async () => { if (bot.saves) bot.files = [...bot.files, `20261223/front_20261223_10000${bot.files.length}.jpg`]; },
} }));
vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: { ensureConnected: () => {} } }));
vi.mock('@/lib/commandBus', () => ({ whenStreamerReady: async () => true, onStreamerCommandReady: () => () => {} }));
vi.mock('@/lib/vision', () => ({ ptz: { snapshot: async () => {} } }));
vi.mock('@/lib/viewRecord', () => ({}));
vi.mock('@/store/viewport', () => ({}));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '10.0.0.1' }) } }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/assetBytes', () => ({ assetBytes: async () => new ArrayBuffer(0) }));
vi.mock('@/lib/ptt', () => ({ ptt: {}, usePtt: { subscribe: () => () => {} }, applyAudioReadback: () => {} }));
import { media, useMedia } from './media';

const empty = useMedia.getState().lists;
beforeEach(() => { vi.useFakeTimers(); useMedia.setState({ lists: empty }); Object.assign(bot, { files: ['20261201/front_20261201_100000.jpg'], saves: true, listFails: false }); });
afterEach(() => vi.useRealTimers());
const shoot = async (opts?: { ptz?: boolean }) => { const p = media.snapshot(undefined, opts); await vi.runAllTimersAsync(); return p; };

it('미디어 화면을 연 적 없는 첫 촬영 — 로봇에 있던 옛 사진을 새 사진으로 세지 않는다', async () => {
  bot.saves = false;
  expect(await shoot()).toMatchObject({ ok: false, msg: expect.stringContaining('저장되지 않았습니다') });
});

it('새 파일이 생기면 저장했다고 한다', async () => {
  expect(await shoot()).toMatchObject({ ok: true, sec: 'photo' });
});

it('찍기 전 목록을 못 받으면 찍기는 하되 저장했다고 하지 않는다', async () => {
  bot.listFails = true;
  const p = media.snapshot();
  await vi.advanceTimersByTimeAsync(10);
  expect(bot.files).toHaveLength(2);
  bot.listFails = false;
  await vi.runAllTimersAsync();
  expect(await p).toMatchObject({ ok: false });
});

it('PTZ 원본도 이번에 생긴 것만', async () => {
  bot.files = ['20261201/ptz_20261201_100000.jpg'];
  expect((await shoot({ ptz: true })).msg).toContain('PTZ 원본은 받지 못했습니다');
});

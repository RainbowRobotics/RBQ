import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, text } from '@/testing/miniReact';
import type { BlackboxSession } from '@/lib/blackbox';

const h = vi.hoisted(() => ({
  fail: {} as Record<string, number>, slow: {} as Record<string, number>, asked: [] as string[],
  session: 'A', noRear: false, why: '끊김', bufs: {} as Record<string, ArrayBuffer>,
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])),
}));
vi.mock('react-native', () => ({
  ...h.stub('View', 'Text', 'FlatList', 'ScrollView', 'Pressable', 'ActivityIndicator', 'TextInput'),
  StyleSheet: { create: (s: unknown) => s, hairlineWidth: 1, absoluteFill: {} }, Platform: { OS: 'web' },
}));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/ui/controls', () => ({ ...h.stub('Slider'), inputVFix: {} }));
vi.mock('@/components/RobotModel3D', () => h.stub('RobotModel3D'));
vi.mock('@/components/BlackBoxDataPanel', () => h.stub('BlackBoxDataPanel'));
vi.mock('@/components/BlackBoxVideo', () => h.stub('BlackBoxVideo'));
vi.mock('@/components/BlackBoxAnalysis', () => ({ ...h.stub('BlackBoxAnalysis'), ANALYSIS_DEFAULT: {} }));
vi.mock('@/lib/layout', () => ({ useCompactH: () => false }));
vi.mock('@/modules/registry', () => ({ staffTools: { useOn: () => false } }));
vi.mock('@/lib/rest', () => {
  const file = async (path: string, body: () => unknown) => {
    const name = path.split('/').pop()!;
    h.asked.push(name);
    if (h.slow[name]) await new Promise((r) => setTimeout(r, h.slow[name]));
    if ((h.fail[name] ?? 0) > 0) { h.fail[name]--; throw new Error(h.why); }
    return body();
  };
  const cam = (start: number) => ({ ok: true, duration_ms: 20, start_epoch_ms: start });
  const start = () => Date.now() - 1000;
  const text: Record<string, () => string> = {
    'meta.json': () => JSON.stringify({ data_tick_ms: 10, data_start_epoch_ms: start(), trigger_epoch_ms: start() }),
    'data.log': () => 'joint.pos[0]\timu.rpy.r\n0\t0\n0\t0',
    'systemlog.log': () => '',
    'video.json': () => JSON.stringify({ front: cam(start()), rear: { ...cam(start()), ok: !h.noRear } }),
  };
  return { rest: {
    blackboxRaw: (_ip: string, path: string) => file(path, () => text[path.split('/').pop()!]()),
    blackboxBinary: (_ip: string, path: string) => file(path, () => (h.bufs[path] = new ArrayBuffer(8))),
    serialNumber: async () => ({ serial_number: 'RB' }),
  } };
});

import { BlackBoxPlayer } from './BlackBoxPlayer';

describe('블랙박스 재생 — 이벤트 영상 다시 받기', () => {
  let m: ReturnType<typeof mount>;
  const player = () => findAll(m.tree, (e) => e.type === 'BlackBoxVideo')[0].props as { sess: BlackboxSession; onRetry: () => void };
  const clips = () => player().sess.video;
  const after = async (sec: number) => { for (let t = 0; t < sec * 2; t++) { await vi.advanceTimersByTimeAsync(500); m.update(); } };
  const times = (name: string) => h.asked.filter((n) => n === name).length;
  const open = async (fail: Record<string, number>, web = true) => {
    vi.stubGlobal('document', web ? {} : undefined);
    h.fail = { 'pcd.bin': 1, ...fail };
    m = mount(() => BlackBoxPlayer({ ip: 'robot', date: '20261225', session: h.session }));
    await vi.advanceTimersByTimeAsync(0);
    m.update();
  };
  beforeEach(() => { vi.useFakeTimers(); h.asked = []; h.slow = {}; h.session = 'A'; h.noRear = false; h.why = '끊김'; });
  afterEach(() => { m.unmount(); vi.useRealTimers(); vi.unstubAllGlobals(); });

  it('한 번 실패는 1.5초 뒤 받아 낸다', async () => {
    await open({ 'rear.mp4': 1 });
    expect(clips().rear?.pending).toBe(true);
    await after(3);
    expect(clips().rear?.buf).toBeTruthy();
  });
  it('뒤 영상만 세 번 실패해도 계속 받아 보고, 이미 받은 앞 영상은 그대로 둔다(다시 받지 않는다)', async () => {
    await open({ 'rear.mp4': 3 });
    const front = clips().front!.buf;
    await after(15);
    expect(clips().rear?.buf).toBeTruthy();
    expect(clips().rear?.pending).toBeFalsy();
    expect(clips().front!.buf).toBe(front);
    expect(times('front.mp4')).toBe(1);
  });
  it('끝내 못 받으면 그 카메라만 실패로 바뀌고, [다시 시도]를 누르면 받아 낸다', async () => {
    await open({ 'rear.mp4': 99 });
    await after(60);
    expect(clips().rear).toMatchObject({ pending: false, failed: true });
    expect(clips().front?.failed).toBeFalsy();
    expect(clips().front?.buf).toBeTruthy();
    expect(times('rear.mp4')).toBe(7);
    h.fail = {};
    player().onRetry(); m.update();
    await after(3);
    expect(clips().rear?.buf).toBeTruthy();
  });
  it('다시 받는 중에 다른 기록으로 바꿔도 앞 기록의 영상이 섞이지 않는다', async () => {
    await open({ 'rear.mp4': 99 });
    h.session = 'B'; h.slow = { 'data.log': 2200, 'rear.mp4': 1200 };
    m.update();
    await after(5);
    expect(clips().front?.buf).toBe(h.bufs['20261225/B/front.mp4']);
  });
  it('앞뒤 모두 끝내 못 받으면 둘 다 실패로 바뀐다', async () => {
    await open({ 'front.mp4': 99, 'rear.mp4': 99 });
    await after(60);
    expect([clips().front, clips().rear]).toMatchObject([{ pending: false, failed: true }, { pending: false, failed: true }]);
  });
  it('video.json 이 끝내 안 와도 둘 다 실패로 바뀐다', async () => {
    await open({ 'video.json': 99 });
    expect(clips()).toEqual({});
    await after(60);
    expect([clips().front, clips().rear]).toMatchObject([{ failed: true }, { failed: true }]);
  });
  it('video.json 이 마지막에야 오고 뒤 카메라는 기록이 없으면, 못 받은 앞만 실패다', async () => {
    h.noRear = true;
    await open({ 'video.json': 6, 'front.mp4': 99 });
    await after(17);
    expect(clips().front).toMatchObject({ failed: true });
    expect(clips().rear).toBeUndefined();
  });
  it('폰·태블릿 앱은 주소로 바로 재생한다 — video.json 만 오면 더 묻지 않는다', async () => {
    await open({ 'video.json': 2 }, false);
    await after(60);
    expect([clips().front, clips().rear]).toMatchObject([{ durationMs: 20 }, { durationMs: 20 }]);
    expect(clips().front?.failed || clips().front?.pending).toBeFalsy();
    expect(times('video.json')).toBe(3);
    expect(times('front.mp4')).toBe(0);
  });
  it('세션을 못 열면 까닭만 적는다 — 내부 주소는 안 보인다', async () => {
    h.why = '/api/blackbox/file?path=20261225%2FA%2Fdata.log → HTTP 404';
    await open({ 'data.log': 1 });
    expect(text(m.tree)).toContain('세션을 불러오지 못했습니다 — 로봇이 처리하지 못했습니다 (HTTP 404)');
    expect(text(m.tree)).not.toContain('/api');
  });
  it('못 불러온 세션 다음에 다른 세션을 고르면 오류가 지워지고 불러온다', async () => {
    await open({ 'data.log': 1 });
    expect(text(m.tree)).toContain('세션을 불러오지 못했습니다');
    h.session = 'B'; m.update();
    await after(1);
    expect(text(m.tree)).not.toContain('세션을 불러오지 못했습니다');
    expect(clips().front?.buf).toBeTruthy();
  });
});

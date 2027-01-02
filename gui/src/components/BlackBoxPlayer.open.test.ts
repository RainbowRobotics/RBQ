import { describe, expect, it, vi } from 'vitest';
import { mount, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  colors: new Proxy({}, { get: () => '#000000' }),
  load: (_session: string): Promise<unknown> => new Promise(() => {}),
  raw: (_path: string): Promise<string> => new Promise(() => {}),
}));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', ScrollView: 'ScrollView', FlatList: 'FlatList', Pressable: 'Pressable', ActivityIndicator: 'ActivityIndicator', TextInput: 'TextInput', StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: h.colors, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/controls', () => ({ Slider: 'Slider', inputVFix: {} }));
vi.mock('@/components/RobotModel3D', () => ({ RobotModel3D: 'RobotModel3D' }));
vi.mock('@/components/BlackBoxDataPanel', () => ({ BlackBoxDataPanel: 'BlackBoxDataPanel' }));
vi.mock('@/components/BlackBoxVideo', () => ({ BlackBoxVideo: 'BlackBoxVideo' }));
vi.mock('@/components/BlackBoxAnalysis', () => ({ BlackBoxAnalysis: 'BlackBoxAnalysis', ANALYSIS_DEFAULT: {} }));
vi.mock('@/components/BlackBoxStatus', () => ({ baseStatusItems: () => [], systemStatusItems: () => [], quadStatusItems: () => [], joyState: () => null, StatusChip: 'StatusChip', BlackBoxStatusGrid: 'BlackBoxStatusGrid' }));
vi.mock('@/lib/layout', () => ({ useCompactH: () => false }));
vi.mock('@/modules/registry', () => ({ staffTools: { useOn: () => false } }));
vi.mock('@/lib/rest', () => ({ rest: { blackboxRaw: (_ip: string, path: string) => h.raw(path) } }));
vi.mock('@/lib/heightmapCloud', () => ({ pickPcdAt: () => null, isHeightmapGait: () => false, HmChannel: {}, STAIR_COLORS: {} }));
vi.mock('@/lib/blackbox', () => ({ loadBlackboxSession: (_ip: string, _d: string, s: string) => h.load(s), fetchBlackboxVideo: async () => null, chan: () => 0, chanOpt: () => undefined }));

import { BlackBoxPlayer } from './BlackBoxPlayer';

describe('BlackBoxPlayer — 로봇이 아직 이어 쓰는 상자', () => {
  const sess = (over: object) => ({ tickMs: 10, frameCount: 3000, startEpochMs: 1, cols: new Map(), numCols: 0, data: new Float32Array(0), logs: [],
    sync: { warn: false, reason: '' }, video: {}, triggers: [{ frame: 2999, reason: 'fall flag' }], open: true, postMs: 1000, ...over });
  const run = async (raw: () => string) => {
    vi.useFakeTimers();
    let loads = 0;
    h.load = () => { loads++; return Promise.resolve(loads === 1 ? sess({}) : sess(JSON.parse(raw()).complete ? { open: false, frameCount: 6000 } : {})); };
    h.raw = () => Promise.resolve(raw());
    const m = mount(() => BlackBoxPlayer({ ip: 'robot', date: '20261228', session: '10_00_00' }));
    const step = async () => { for (let i = 0; i < 6; i++) { await Promise.resolve(); m.update(); } };
    await step();
    return { m, step, loads: () => loads };
  };

  it('다 되면 세션을 다시 받는다', async () => {
    let done = false, post = 1000;
    const r = await run(() => JSON.stringify(done ? { complete: true } : { complete: false, post_ms: (post += 3000) }));
    expect(text(r.m.tree)).toContain('로봇이 이어서 기록하는 중');
    for (let i = 0; i < 5; i++) { vi.advanceTimersByTime(3000); await r.step(); }
    expect(r.loads()).toBe(1);
    done = true;
    vi.advanceTimersByTime(3000); await r.step();
    expect(r.loads()).toBe(2);
    expect(text(r.m.tree)).not.toContain('로봇이 이어서 기록하는 중');
    vi.useRealTimers();
  });

  it('다시 받기가 한 번 실패해도 다음에 또 받고, 그 사이 다른 세션을 고르면 버린다', async () => {
    vi.useFakeTimers();
    let n = 0;
    let late: (v: unknown) => void = () => {};
    h.load = (s) => {
      if (s === '11_00_00') return Promise.resolve(sess({ open: false, triggers: [{ frame: 1, reason: 'second' }] }));
      n++;
      return n === 1 ? Promise.resolve(sess({})) : n === 2 ? Promise.reject(new Error('순단')) : new Promise((r) => { late = r; });
    };
    h.raw = () => Promise.resolve(JSON.stringify({ complete: true }));
    let session = '10_00_00';
    const m = mount(() => BlackBoxPlayer({ ip: 'robot', date: '20261228', session }));
    const step = async () => { for (let i = 0; i < 8; i++) { await Promise.resolve(); m.update(); } };
    await step();
    vi.advanceTimersByTime(3000); await step();
    expect(n).toBe(2);
    vi.advanceTimersByTime(3000); await step();
    expect(n).toBe(3);
    session = '11_00_00'; m.update(); await step();
    late(sess({ open: false, triggers: [{ frame: 1, reason: 'first' }] })); await step();
    expect(text(m.tree)).toContain('second');
    expect(text(m.tree)).not.toContain('first');
    vi.useRealTimers();
  });

  it('길이가 더 늘지 않으면 도중에 끊긴 기록이다', async () => {
    const r = await run(() => JSON.stringify({ complete: false, post_ms: 11_000 }));
    for (let i = 0; i < 5; i++) { vi.advanceTimersByTime(3000); await r.step(); }
    expect(text(r.m.tree)).toContain('도중에 끊긴 기록');
    vi.useRealTimers();
  });
});

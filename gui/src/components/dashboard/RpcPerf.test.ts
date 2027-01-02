import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  stats: vi.fn(), HttpError: class extends Error { constructor(public status: number) { super(); } },
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])),
}));
vi.mock('react-native', () => h.stub('View', 'Text'));
vi.mock('expo-linear-gradient', () => h.stub('LinearGradient'));
vi.mock('react-native-svg', () => ({ default: 'Svg', ...h.stub('Line', 'Path', 'Rect', 'Text') }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {} }) }));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/ui/controls', () => h.stub('Segmented'));
vi.mock('@/lib/dashType', () => ({ useDashType: () => ({}) }));
vi.mock('@/lib/rest', () => ({ rest: { systemStats: h.stats }, HttpError: h.HttpError }));

import { useSystemStats } from './RpcPerf';

describe('useSystemStats', () => {
  beforeEach(() => { vi.useFakeTimers(); h.stats.mockReset(); });
  afterEach(() => { vi.useRealTimers(); });
  const reply = (...ts: number[]) => ({ layout: {}, window_s: 600, samples: ts.map((x) => ({ t: x })) });

  it('답이 늦으면 다음 요청을 쌓지 않고, 답이 오면 1초 뒤 이어서 묻는다', async () => {
    let answer!: (v: unknown) => void;
    h.stats.mockImplementationOnce(() => new Promise((r) => { answer = r; })).mockResolvedValue(reply());
    const m = mount(() => useSystemStats('robot', 'connected', true));
    await vi.advanceTimersByTimeAsync(5000);
    expect(h.stats).toHaveBeenCalledTimes(1);
    answer(reply(7, 8));
    await vi.advanceTimersByTimeAsync(1000);
    expect(h.stats).toHaveBeenCalledTimes(2);
    expect(h.stats).toHaveBeenLastCalledWith('robot', 8);
    m.unmount();
    await vi.advanceTimersByTimeAsync(3000);
    expect(h.stats).toHaveBeenCalledTimes(2);
  });
  it('잠깐 실패하면 다시 묻고, 404 면 멈춘다', async () => {
    h.stats.mockRejectedValueOnce(new Error('응답 없음')).mockRejectedValue(new h.HttpError(404));
    const m = mount(() => useSystemStats('robot', 'connected', true));
    await vi.advanceTimersByTimeAsync(10_000);
    m.update();
    expect(h.stats).toHaveBeenCalledTimes(2);
    expect((m.tree as { old: boolean }).old).toBe(true);
    m.unmount();
  });
});

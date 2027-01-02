import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';

const h = vi.hoisted(() => ({ read: vi.fn(), put: vi.fn(async () => {}) }));
vi.mock('@/lib/rest', () => ({ actions: { visionHeightmapRead: h.read, visionHeightmapSettings: h.put } }));
vi.mock('@/lib/vision', () => ({ setNightMode: vi.fn() }));
vi.mock('@/lib/stealth', () => ({ setStealthMode: vi.fn() }));
vi.mock('@/store/robotSettings', () => ({ useRobotSettings: { subscribe: () => () => {} }, bindRobotCache: () => {} }));
vi.mock('@/store/robot', async () => {
  const { create } = await import('zustand');
  return { useRobot: create(() => ({ ip: 'A', robot: null })) };
});

import { useRobot } from '@/store/robot';
import { useVisionToggles, HM_PENDING_MS } from './visionToggles';

const vt = () => useVisionToggles.getState();
const shown = () => [vt().hmStairs, vt().hmEdge];

describe('readHeightmap — 로봇이 쓰는 계단 맵·모서리 회피', () => {
  beforeEach(() => {
    vi.useFakeTimers();
    vi.advanceTimersByTime(60_000);
    vi.setSystemTime(Date.now() + 60_000);
    h.read.mockReset();
    useRobot.setState({ ip: 'A' } as never);
    useVisionToggles.setState({ hmStairs: false, hmEdge: false });
  });
  afterEach(() => { vi.useRealTimers(); });

  it('읽은 값으로 스위치를 맞춘다', async () => {
    h.read.mockResolvedValue({ settings: { stairs: true, edge: true } });
    expect(await vt().readHeightmap('A')).toBe(true);
    expect(shown()).toEqual([true, true]);
  });

  it('못 읽으면(404·빈 응답) 값을 두고 false, 429 는 다음 차례로', async () => {
    useVisionToggles.setState({ hmStairs: true });
    h.read.mockRejectedValueOnce(Object.assign(new Error(), { status: 404 }));
    expect(await vt().readHeightmap('A')).toBe(false);
    h.read.mockResolvedValueOnce({});
    expect(await vt().readHeightmap('A')).toBe(false);
    h.read.mockRejectedValueOnce(Object.assign(new Error(), { status: 429 }));
    expect(await vt().readHeightmap('A')).toBe(null);
    expect(shown()).toEqual([true, false]);
  });

  it('누르기 전에 나간 읽기와 누른 직후의 읽기는 버리고, 그 뒤엔 로봇 값을 따른다', async () => {
    let answer!: (v: unknown) => void;
    h.read.mockReturnValueOnce(new Promise((r) => { answer = r; }));
    const before = vt().readHeightmap('A');
    vt().putHeightmap('A', 'stairs', true);
    vi.setSystemTime(Date.now() + HM_PENDING_MS + 1);
    answer({ settings: { stairs: false, edge: false } });
    expect(await before).toBe(null);
    expect(shown()).toEqual([true, false]);

    vt().putHeightmap('A', 'edge', true);
    h.read.mockResolvedValue({ settings: { stairs: false, edge: false } });
    expect(await vt().readHeightmap('A')).toBe(null);
    expect(shown()).toEqual([true, true]);
    vi.setSystemTime(Date.now() + HM_PENDING_MS + 1);
    expect(await vt().readHeightmap('A')).toBe(true);
    expect(shown()).toEqual([false, false]);
  });

  it('응답 전에 다른 로봇으로 옮기면 버린다', async () => {
    h.read.mockImplementation(async () => { useRobot.setState({ ip: 'B' } as never); return { settings: { stairs: true, edge: true } }; });
    expect(await vt().readHeightmap('A')).toBe(null);
    expect(shown()).toEqual([false, false]);
  });
});

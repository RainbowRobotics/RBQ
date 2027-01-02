import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ set: vi.fn(async (_ip: string, _v: unknown) => ({ results: [{ ok: true }] })) }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', Pressable: 'Pressable', Platform: { OS: 'web' }, StyleSheet: { create: (s: unknown) => s } }));
vi.mock('react-native-svg', () => ({ default: 'Svg', Circle: 'C', Defs: 'D', Ellipse: 'E', Line: 'L', LinearGradient: 'LG', Path: 'P', Rect: 'R', Stop: 'S', Text: 'T' }));
vi.mock('@/components/ui/controls', () => ({ Toggle: 'Toggle' }));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));
vi.mock('@/lib/rest', () => ({ rest: { ptzParamSet: h.set, ptzParamGet: async () => ({ values: {} }) } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: 'robot' }) } }));
vi.mock('@/store/settings', () => ({ useSettings: (f: (s: unknown) => unknown) => f({ panelCollapsed: {} }) }));

import { ThermalLayer, ThermalPop, useThermalSettings } from './ThermalControls';
import { useThermalView } from '@/lib/thermalView';

const open = () => mount(() => ThermalPop({ kind: 'tRange', onDraw: () => {}, onPresets: () => {} }));
const plus = (tree: unknown) => findAll(tree, (e) => !!e.props.onStep && e.props.label === '+').pop()!;

describe('열화상 고정 범위 −/+ — 창을 닫아도 바꾼 값은 로봇에 간다', () => {
  beforeEach(() => { vi.useFakeTimers(); h.set.mockClear(); useThermalSettings.setState({ rangeMode: 1, lo: 20, hi: 40 }); });
  afterEach(() => vi.useRealTimers());

  it('0.5 s 안에 닫으면 닫는 순간 한 번 보낸다', () => {
    const m = open();
    plus(m.tree).props.onStep();
    const hi = useThermalSettings.getState().hi;
    expect(hi).toBeGreaterThan(40);
    m.unmount();
    expect(h.set.mock.calls).toEqual([['robot', { thermal_range_min: 20, thermal_range_max: hi }]]);
    vi.advanceTimersByTime(1000);
    expect(h.set).toHaveBeenCalledTimes(1);
  });
  it('이미 보냈거나 바꾼 게 없으면 닫을 때 보내지 않는다', () => {
    const m = open();
    plus(m.tree).props.onStep();
    vi.advanceTimersByTime(500);
    expect(h.set).toHaveBeenCalledTimes(1);
    m.unmount();
    open().unmount();
    expect(h.set).toHaveBeenCalledTimes(1);
  });
});

describe('온도 눈금 판 — 오른쪽 카드가 덮은 만큼 안쪽으로', () => {
  const panelRight = (height: number, cover: number) => {
    const point = { x: 0, y: 0 };
    useThermalView.setState({ at: Date.now(), view: { width: 384, height, palette: 1, lo: 20, hi: 40, min: 20, max: 40, min_point: point, max_point: point, regions: [], rois: [] } });
    const m = mount(() => ThermalLayer({ cover }));
    (m.tree as any).props.onLayout({ nativeEvent: { layout: { width: 1280, height: 720 } } });
    m.update();
    const marks = findAll(m.tree, (e) => !!e.props.view)[0] as any;
    const panel = findAll(marks.type(marks.props), (e) => e.type === 'R' && e.props.rx === 8)[0];
    m.unmount();
    return panel.props.x + panel.props.width;
  };
  it('그림이 칸을 꽉 채우면(16:9) 카드 안쪽 끝에 선다', () => { expect(panelRight(216, 104)).toBe(1280 - 104 - 6); });
  it('여백이 카드보다 넓거나(4:3) 카드가 없으면 그림 끝 그대로', () => {
    expect(panelRight(288, 104)).toBe(1120 - 6);
    expect(panelRight(216, 0)).toBe(1280 - 6);
  });
});

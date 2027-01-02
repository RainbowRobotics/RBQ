import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, text } from '@/testing/miniReact';

const h = vi.hoisted(() => {
  const mod = process.getBuiltinModule('node:module') as unknown as { _load: (id: string, ...a: unknown[]) => unknown };
  const load = mod._load;
  mod._load = (id, ...a) => (id.endsWith('.png') ? 1 : load(id, ...a));
  return { sent: [] as string[], marker: { detected: true, cam: 4, ver: 1, uMin: 0.4, uMax: 0.5, vMin: 0.4, vMax: 0.5 } };
});
vi.mock('react-native', () => ({
  View: 'View', Text: 'Text', Pressable: 'Pressable', Image: 'Image', StyleSheet: { create: (s: unknown) => s },
  Animated: { View: 'View', Value: class { interpolate() {} setValue() {} stopAnimation() {} }, timing: () => ({ start() {} }) },
}));
vi.mock('@/theme', () => ({ useTheme: () => ({ radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/CameraCalib', () => ({ useCamCalibRunning: () => false }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f({ markerState: h.marker }) }));
vi.mock('@/store/robot', () => ({ useRobot: (f: (s: unknown) => unknown) => f({ robot: { docking_status: 0 } }) }));
vi.mock('@/store/visionToggles', () => ({ useVisionToggles: (f: (s: unknown) => unknown) => f({ dockOverride: false }), dockScanOn: () => true }));
vi.mock('@/store/inputMode', () => ({ useInputMode: () => 'pc' }));
vi.mock('@/store/viewport', () => ({ useBottomUse: () => undefined, useViewport: (f: (s: unknown) => unknown) => f({ bottomUse: {} }) }));
vi.mock('@/lib/connection', () => ({ connection: { sendMotion: (n: string) => { h.sent.push(n); } } }));

import { MARKER_CAM } from '@/lib/arucoState';
import { DockScanOverlay } from './DockScanOverlay';

type El = ReturnType<typeof findAll>[number];
const surface = (e: El): El['props'] => (e.props.onPressIn ? e.props : surface(mount(() => (e.type as (p: unknown) => unknown)(e.props)).tree as El));

const open = (cam: number, variant: 'modern' | 'legacy') => {
  h.marker = { ...h.marker, cam };
  const m = mount(() => DockScanOverlay({ viewKind: 'front', active: true, variant }));
  (m.tree as El).props.onLayout({ nativeEvent: { layout: { width: 1280, height: 720 } } });
  m.update();
  return m.tree;
};

beforeEach(() => { h.sent = []; vi.useFakeTimers(); });
afterEach(() => { vi.useRealTimers(); });

describe('영상 위 도킹 시작은 길게 눌러야 나간다', () => {
  it.each([
    ['상자·단추', MARKER_CAM.front, 'modern', 2], ['참조 그림·단추', MARKER_CAM.bottom, 'modern', 2], ['옛 화면의 상자·참조 그림·단추', MARKER_CAM.front, 'legacy', 3],
  ] as const)('%s — 한 번 탭으로는 안 나가고, 다 누르면 한 번 나간다', (_name, cam, variant, count) => {
    const tree = open(cam, variant);
    expect(findAll(tree, (e) => !!e.props.onPress)).toEqual([]);
    const holds = findAll(tree, (e) => !!e.props.onFire);
    expect(holds).toHaveLength(count);
    for (const e of holds) {
      const s = surface(e);
      h.sent = [];
      s.onPressIn(); vi.advanceTimersByTime(300); s.onPressOut(); vi.advanceTimersByTime(2000);
      expect(h.sent).toEqual([]);
      s.onPressIn(); vi.advanceTimersByTime(800); s.onPressOut(); vi.advanceTimersByTime(2000);
      expect(h.sent).toEqual(['dock']);
    }
  });

  it('단추에 길게 누르라고 늘 적혀 있다 — 짧게 눌러 안 되는 까닭', () => {
    const pill = findAll(open(MARKER_CAM.front, 'modern'), (e) => !!e.props.onFire).pop()!;
    expect(text(pill.props.children(false))).toBe('도킹 시작길게 누르면 로봇이 걷기 시작합니다');
    expect(text(pill.props.children(true))).toContain('계속 누르고 계세요…');
  });

  it('누르는 동안에도 긴 안내 글이 자리를 지킨다(폭이 안 준다)', () => {
    const pill = findAll(open(MARKER_CAM.front, 'modern'), (e) => !!e.props.onFire).pop()!;
    const line = (holding: boolean, s: string) => findAll(pill.props.children(holding), (e) => e.type === 'Text' && text(e) === s)[0]?.props.style;
    const flat = (st: unknown) => Object.assign({}, ...[st].flat());
    expect(flat(line(false, '길게 누르면 로봇이 걷기 시작합니다')).opacity ?? 1).toBe(1);
    expect(flat(line(true, '길게 누르면 로봇이 걷기 시작합니다'))).toMatchObject({ opacity: 0 });
    expect(flat(line(true, '계속 누르고 계세요…'))).toMatchObject({ position: 'absolute' });
  });
});

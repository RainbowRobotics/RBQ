import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  any: () => new Proxy({}, { has: () => true, get: (_, k) => (typeof k === 'symbol' || k === 'then' ? undefined : k.startsWith('use') ? () => ({}) : k) }),
}));
vi.mock('react-native', () => ({
  View: 'View', Text: 'Text', Pressable: 'Pressable', Platform: { OS: 'android' }, StyleSheet: { create: (s: unknown) => s, absoluteFill: {}, flatten: (s: unknown) => s },
  PanResponder: { create: (c: object) => ({ panHandlers: c }) }, useWindowDimensions: () => ({ width: 1280, height: 720 }),
}));
vi.mock('react-native-reanimated', () => ({ default: { View: 'Animated' } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {} }) }));
vi.mock('@/lib/rest', () => ({ actions: {}, restErrorText: String }));
vi.mock('@/lib/commandBus', () => ({ streamerCommand: async () => ({}), streamerDcActive: () => true }));
vi.mock('@/lib/visionSources', () => ({
  useAvailableSources: () => [{ key: 'front', kind: 'camera', streamId: 1, label: 'Front' }], lidarRgbActive: () => false,
  DOCK_STREAM_ID: 15, NO_STREAM_ID: 0, STAIRS_STREAM_ID: 5,
}));
vi.mock('@/lib/spectating', () => ({ useSpectating: () => false }));
vi.mock('@/lib/simEngine', () => ({ simEngine: {}, useSimCourse: () => null, parMs: () => 0 }));
vi.mock('@/components/SimScene', () => ({ useSimScene: () => null }));
vi.mock('@/lib/connection', h.any);
vi.mock('@/lib/stealth', h.any);
vi.mock('@/lib/vision', h.any);
vi.mock('@/lib/media', () => ({ useMedia: () => false }));
vi.mock('@/lib/simCourse', h.any);
vi.mock('@/lib/simGame', h.any);
vi.mock('@/components/anim', h.any);
vi.mock('@/components/Icon', h.any);
vi.mock('@/components/RobotModel3D', () => ({ RobotModel3D: 'RobotModel3D', OBSMAP_3D_W: 0.7 }));
vi.mock('@/components/SimHost', h.any);
vi.mock('@/components/panels/settings/common', h.any);
vi.mock('@/components/panels/HumanFollowingPanel', h.any);
vi.mock('@/components/CameraView', h.any);
vi.mock('@/components/control/WallMapView', h.any);
vi.mock('@/components/control/SlamMapView', h.any);
vi.mock('@/components/control/ViewSettingsPopover', h.any);
vi.mock('@/components/control/PtzOverlay', h.any);
vi.mock('@/components/P2gTapMarker', h.any);
vi.mock('@/components/DockScanOverlay', h.any);
vi.mock('@/components/DockView', h.any);
vi.mock('@/components/P2gOverlay', h.any);
vi.mock('@/components/DriveGuideOverlay', h.any);
vi.mock('@/components/FrontFootRefOverlay', h.any);

import { useTelemetry } from '@/store/telemetry';
import { useViewport } from '@/store/viewport';
import { Viewport } from './Viewport';

const look = (followingRunning: boolean | undefined) => {
  useTelemetry.setState({ robot: { followingRunning } as never });
  const { tree } = mount(() => Viewport({ selectedKey: 'front', onSelect() {}, onToggleOpen() {}, maximized: true, followingFront: true }));
  return {
    aim: findAll(tree, (e) => !!e.props.onPanResponderRelease),
    overlay: findAll(tree, (e) => (e.type as unknown) === 'P2gOverlay')[0].props.active,
    follow: findAll(tree, (e) => (e.type as unknown) === 'HumanFollowingFront').length,
  };
};

describe('Viewport — 사람 추종 중 Point to Go', () => {
  beforeEach(() => { useViewport.setState({ key: 'front', p2g: true }); });

  it('추종 중이면 켜 둔 채라도 찍는 층을 걷고, 그 자리에 추종 화면을 보인다', () => {
    expect(look(true)).toEqual({ aim: [], overlay: false, follow: 1 });
  });

  it.each([['추종하지 않으면', false], ['추종 상태를 안 보내는 옛 로봇은', undefined]])('%s 전처럼 찍는 층이 있다', (_n, following) => {
    const v = look(following);
    expect([v.aim.length, v.overlay, v.follow]).toEqual([1, true, 0]);
  });
});

import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { flush, mount, text } from '@/testing/miniReact';
import type { SensorState } from '@/lib/sensorState';

const h = vi.hoisted(() => {
  const M = process.getBuiltinModule('module') as unknown as { _load: (id: string, ...a: unknown[]) => unknown };
  const load = M._load;
  M._load = (id, ...a) => (id.endsWith('.png') ? 1 : load(id, ...a));
  return {
    robot: { ip: 'robot', conn: 'connected' }, subs: [] as ((s: unknown) => void)[], stop: vi.fn(() => true),
    stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])),
  };
});
vi.mock('react-native', () => ({ ...h.stub('View', 'Text', 'Image'), StyleSheet: { create: (s: unknown) => s }, useWindowDimensions: () => ({ width: 1280 }) }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/ui/controls', () => h.stub('Select'));
vi.mock('@/components/CameraCheckModals', () => h.stub('Frame', 'ActBtn', 'Line', 'TitleRule'));
vi.mock('@/components/panels/settings/common', () => h.stub('SBtn'));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/lib/cameraCheckView', () => ({ cameraName: String }));
vi.mock('@/lib/vision', () => ({ visionRequest: { stopCameraCalib: h.stop } }));
vi.mock('@/lib/iniSetting', () => ({ INI_SOURCES: [] }));
vi.mock('@/lib/rest', () => ({ actions: { oakCalibGet: async () => null, jigCalibGet: async () => null } }));
vi.mock('@/store/capability', () => ({ useFeatures: { getState: () => ({}) } }));
vi.mock('@/store/robot', () => ({ useRobot: Object.assign((f: (s: unknown) => unknown) => f(h.robot), { getState: () => h.robot, subscribe: (f: (s: unknown) => void) => { h.subs.push(f); } }) }));

import { CameraCalibBanner, CameraCalibOverlays } from './CameraCalib';
import { useTelemetry } from '@/store/telemetry';

const oak = (camCalibRunning: boolean, camCalibSuccess = false) =>
  Array.from({ length: 6 }, (_, i) => ({ name: `S${i}`, camCalibRunning: i >= 4 && camCalibRunning, camCalibSuccess: i >= 4 && camCalibSuccess, camCalibStep: 0x20 })) as SensorState[];
const conn = (c: string) => { h.robot = { ...h.robot, conn: c }; h.subs.forEach((f) => f(h.robot)); };

describe('카메라 보정 중 비전이 끊겼을 때', () => {
  let overlays: ReturnType<typeof mount>, banner: ReturnType<typeof mount>;
  const show = async () => { overlays.update(); await flush(); overlays.update(); banner.update(); return text(banner.tree); };
  beforeEach(async () => {
    conn('connected');
    overlays = mount(CameraCalibOverlays); banner = mount(CameraCalibBanner);
    await show();
    useTelemetry.getState().applySensorStates(oak(true));
    expect(await show()).toBe('카메라 캘리브레이션 진행 중');
    conn('connecting');
    useTelemetry.getState().clearVisionData();
  });
  afterEach(() => { overlays.unmount(); banner.unmount(); conn('disconnected'); useTelemetry.getState().clearVisionData(); });

  it('실패로 끝내지 않고 연결이 끊겼다고 말한다', async () => {
    expect(await show()).toBe('연결 끊김 — 카메라 캘리브레이션은 계속 진행 중일 수 있음');
  });
  it('다시 붙어 아직 도는 중이면 진행 중, 끝나 있으면 그 결과', async () => {
    await show();
    conn('connected');
    useTelemetry.getState().applySensorStates(oak(true));
    expect(await show()).toBe('카메라 캘리브레이션 진행 중');
    useTelemetry.getState().applySensorStates(oak(false, true));
    expect(await show()).toBe('카메라 캘리브레이션 완료');
  });
  it('사용자가 연결을 끝내면 진행 표시를 걷고 결과를 지어내지 않는다', async () => {
    await show();
    conn('disconnected');
    expect(await show()).toBe('');
  });
});

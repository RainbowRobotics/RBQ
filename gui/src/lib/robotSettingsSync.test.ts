import { describe, it, expect, vi } from 'vitest';

const sync = vi.hoisted(() => {
  type State = { ip: string; conn: string; robot?: { gait_id: number } };
  const settings = { visionWalkEnabled: true, setVisionWalkEnabled: vi.fn((v: boolean) => { settings.visionWalkEnabled = v; }) };
  return { settings, state: { ip: 'robot', conn: 'connected', robot: { gait_id: 49 } } as State,
    listener: undefined as undefined | ((s: State, prev: State) => void) };
});
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => sync.settings } }));
vi.mock('@/lib/gait', () => ({ RL_GAIT: { RL_WALK: 49, RL_WALK_VISION: 48, RL_TROT_ECO: 50, RL_TROT_VISION_ECO: 51 } }));

vi.mock('@/lib/rest', () => ({
  actions: {},
  WEBRTC_RES: [{ width: 1280, height: 720 }, { width: 960, height: 540 }, { width: 640, height: 360 }],
}));
vi.mock('@/store/telemetry', () => ({ useTelemetry: { subscribe: () => () => {} } }));
vi.mock('@/store/visionToggles', () => ({ useVisionToggles: { getState: () => ({}), setState: () => {} } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => sync.state,
  subscribe: (listener: typeof sync.listener) => { sync.listener = listener; } } }));
vi.mock('@/lib/commandBus', () => ({ onStreamerCommandReady: () => () => {} }));
import { installRobotSettingsSync, projectorOnFrom, resIndexFrom } from './robotSettingsSync';

const s = (projector: boolean, projectorOn: boolean) => ({ projector, projectorOn });

describe('로봇 실제값 해석', () => {
  it('키 매핑 양방향 전환·경유 gait·재연결을 토글에 반영하고 GUI 선택은 반복 상태로 덮지 않는다', () => {
    installRobotSettingsSync();
    expect(sync.settings.visionWalkEnabled).toBe(false);
    const receive = (id: number, conn = 'connected') => {
      const prev = sync.state;
      sync.state = { ...prev, conn, robot: { gait_id: id } };
      sync.listener!(sync.state, prev);
    };
    receive(30);
    expect(sync.settings.visionWalkEnabled).toBe(false);
    receive(48);
    expect(sync.settings.visionWalkEnabled).toBe(true);
    receive(30);
    expect(sync.settings.visionWalkEnabled).toBe(true);
    receive(49);
    expect(sync.settings.visionWalkEnabled).toBe(false);
    sync.settings.setVisionWalkEnabled(true);
    receive(49);
    expect(sync.settings.visionWalkEnabled).toBe(true);
    receive(49, 'disconnected');
    receive(49);
    expect(sync.settings.visionWalkEnabled).toBe(true);
    receive(49);
    expect(sync.settings.visionWalkEnabled).toBe(false);
    receive(51);
    expect(sync.settings.visionWalkEnabled).toBe(true);
    receive(50);
    expect(sync.settings.visionWalkEnabled).toBe(false);
    receive(49);
    receive(49, 'disconnected');
    sync.settings.setVisionWalkEnabled(true);
    receive(49);
    receive(1);
    expect(sync.settings.visionWalkEnabled).toBe(true);
    receive(50);
    receive(1);
    expect(sync.settings.visionWalkEnabled).toBe(false);
  });
  it('IR 프로젝터 — 프로젝터 달린 센서가 없으면 모름, 하나라도 켜져 있으면 켜짐', () => {
    expect(projectorOnFrom(undefined)).toBeUndefined();
    expect(projectorOnFrom([s(false, false)])).toBeUndefined();
    expect(projectorOnFrom([s(true, false), s(false, true)])).toBe(false);
    expect(projectorOnFrom([s(true, false), s(true, true)])).toBe(true);
  });

  it('해상도 — 사다리에 있는 값만 인덱스로, 모르는 값은 표시를 바꾸지 않는다', () => {
    expect(resIndexFrom({ width: 960, height: 540 })).toBe(1);
    expect(resIndexFrom({ width: 1920, height: 1080 })).toBeUndefined();
    expect(resIndexFrom(undefined)).toBeUndefined();
  });
});

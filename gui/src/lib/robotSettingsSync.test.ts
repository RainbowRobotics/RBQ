import { describe, it, expect, vi } from 'vitest';

const sync = vi.hoisted(() => {
  type State = { ip: string; conn: string; isMine: boolean; robot?: { gait_id: number } };
  const settings = { visionWalkEnabled: true, setVisionWalkEnabled: vi.fn((v: boolean) => { settings.visionWalkEnabled = v; }),
    obsAvoidMargin: 0.2, obsAvoidRange: 0.7, obsAvoidMode: 'stop', obsHeightAdjust: true, obsHeightMargin: 0.1,
    obsAvoidEnabled: true, setObsAvoidEnabled: (v: boolean) => { settings.obsAvoidEnabled = v; } };
  return { settings, state: { ip: 'robot', conn: 'connected', isMine: true, robot: { gait_id: 49 } } as State,
    listeners: [] as ((s: State, prev: State) => void)[],
    telemetry: [] as ((s: any, prev: any) => void)[],
    ready: [] as (() => void)[],
    obsMargin: vi.fn(() => Promise.resolve()), obsRange: vi.fn(() => Promise.resolve()),
    obsStop: vi.fn(() => Promise.resolve()), obsHeight: vi.fn(() => Promise.resolve()) };
});
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => sync.settings } }));
vi.mock('@/lib/gait', () => ({ RL_GAIT: { RL_WALK: 49, RL_WALK_VISION: 48, RL_TROT_ECO: 50, RL_TROT_VISION_ECO: 51 } }));

vi.mock('@/lib/rest', () => ({
  actions: { visionObsMargin: sync.obsMargin, visionObsRange: sync.obsRange, visionObsStopMode: sync.obsStop, visionObsHeightAdjust: sync.obsHeight },
  WEBRTC_RES: [{ width: 1280, height: 720 }, { width: 960, height: 540 }, { width: 640, height: 360 }],
}));
vi.mock('@/store/telemetry', () => ({ useTelemetry: { subscribe: (fn: (s: any, prev: any) => void) => { sync.telemetry.push(fn); return () => {}; } } }));
vi.mock('@/store/visionToggles', () => ({ useVisionToggles: { getState: () => ({}), setState: () => {} } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => sync.state,
  subscribe: (l: (typeof sync.listeners)[0]) => { sync.listeners.push(l); } } }));
vi.mock('@/lib/commandBus', () => ({ onStreamerCommandReady: (fn: () => void) => { sync.ready.push(fn); return () => {}; } }));
import { installRobotSettingsSync, projectorOnFrom, resIndexFrom } from './robotSettingsSync';
import { useFeatures } from '@/store/capability';

const s = (projector: boolean, projectorOn: boolean) => ({ projector, projectorOn });

describe('로봇 실제값 해석', () => {
  it('키 매핑 양방향 전환·경유 gait·재연결을 토글에 반영하고 GUI 선택은 반복 상태로 덮지 않는다', () => {
    installRobotSettingsSync();
    expect(sync.settings.visionWalkEnabled).toBe(false);
    const receive = (id: number, conn = 'connected') => {
      const prev = sync.state;
      sync.state = { ...prev, conn, robot: { gait_id: id } };
      sync.listeners.forEach((l) => l(sync.state, prev));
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

  it('장애물 회피 — 스위치는 로봇이 보내는 값을 매번 따른다(재시작·재연결·끊김 포함)', () => {
    installRobotSettingsSync();
    let prev: any = {};
    const rx = (robot?: { obsAvoidEnabled: boolean }) => { const s = { robot }; sync.telemetry.forEach((fn) => fn(s, prev)); prev = s; };
    rx({ obsAvoidEnabled: false });
    expect(sync.settings.obsAvoidEnabled).toBe(false);
    rx({ obsAvoidEnabled: true });
    expect(sync.settings.obsAvoidEnabled).toBe(true);
    rx({ obsAvoidEnabled: false });
    expect(sync.settings.obsAvoidEnabled).toBe(false);
    rx({ obsAvoidEnabled: true });
    rx(undefined);
    expect(sync.settings.obsAvoidEnabled).toBe(false);
  });

  it('해상도 — 사다리에 있는 값만 인덱스로, 모르는 값은 표시를 바꾸지 않는다', () => {
    expect(resIndexFrom({ width: 960, height: 540 })).toBe(1);
    expect(resIndexFrom({ width: 1920, height: 1080 })).toBeUndefined();
    expect(resIndexFrom(undefined)).toBeUndefined();
  });

  it('안전거리·회피 허용 범위 — 스트리머 채널이 열릴 때마다 앱 값을 로봇에 보낸다', async () => {
    installRobotSettingsSync();
    sync.ready.forEach((fn) => fn());
    await vi.waitFor(() => expect(sync.obsRange).toHaveBeenCalledWith('robot', 0.7));
    expect(sync.obsMargin).toHaveBeenCalledWith('robot', 0.2);

    sync.settings.obsAvoidRange = 0.9;
    sync.ready.forEach((fn) => fn());
    await vi.waitFor(() => expect(sync.obsRange).toHaveBeenLastCalledWith('robot', 0.9));
  });

  it('회피 방식(정지·피해가기)·높이 적응도 — 화면은 정지인데 재시작한 로봇이 옆으로 피해 가지 않게', async () => {
    installRobotSettingsSync();
    sync.ready.forEach((fn) => fn());
    await vi.waitFor(() => expect(sync.obsHeight).toHaveBeenCalledWith('robot', true, 0.1));
    expect(sync.obsStop).toHaveBeenCalledWith('robot', true);

    Object.assign(sync.settings, { obsAvoidMode: 'avoid', obsHeightAdjust: false });
    sync.ready.forEach((fn) => fn());
    await vi.waitFor(() => expect(sync.obsHeight).toHaveBeenLastCalledWith('robot', false, 0.1));
    expect(sync.obsStop).toHaveBeenLastCalledWith('robot', false);
  });

  it('높이 적응이 없는 로봇에는 다른 로봇에서 켜 둔 값이라도 꺼짐으로 보낸다 — 스위치가 감춰져 사람이 끌 수 없다', async () => {
    installRobotSettingsSync();
    sync.settings.obsHeightAdjust = true;
    useFeatures.setState({ features: { height_adjust: false } });
    sync.obsHeight.mockClear();
    sync.ready.forEach((fn) => fn());
    await vi.waitFor(() => expect(sync.obsHeight).toHaveBeenCalledWith('robot', false, 0.1));
    expect(sync.settings.obsHeightAdjust).toBe(true);
    useFeatures.setState({ features: null });
    sync.settings.obsHeightAdjust = false;
  });

  it('로봇의 기능 답이 값보다 늦게 와도 — 높이 적응이 없는 로봇으로 밝혀지면 이미 나간 켜짐을 꺼짐으로 다시 보낸다', async () => {
    installRobotSettingsSync();
    sync.settings.obsHeightAdjust = true;
    sync.obsHeight.mockClear();
    sync.ready.forEach((fn) => fn());
    await vi.waitFor(() => expect(sync.obsHeight).toHaveBeenLastCalledWith('robot', true, 0.1));
    useFeatures.setState({ features: { height_adjust: false } });
    await vi.waitFor(() => expect(sync.obsHeight).toHaveBeenLastCalledWith('robot', false, 0.1));
    useFeatures.setState({ features: null });
    sync.settings.obsHeightAdjust = false;
  });

  it('회피 값은 조종권이 있을 때만 — 구경하는 기기가 붙어 조종하는 사람의 값을 덮지 않게, 조종권을 얻으면 그때 보낸다', async () => {
    const own = (isMine: boolean) => {
      const prev = sync.state;
      sync.state = { ...prev, isMine };
      sync.listeners.forEach((l) => l(sync.state, prev));
    };
    installRobotSettingsSync();
    own(false);
    [sync.obsMargin, sync.obsRange, sync.obsStop, sync.obsHeight].forEach((f) => f.mockClear());
    sync.ready.forEach((fn) => fn());
    await new Promise((r) => setTimeout(r, 20));
    [sync.obsMargin, sync.obsRange, sync.obsStop, sync.obsHeight].forEach((f) => expect(f).not.toHaveBeenCalled());

    own(true);
    await vi.waitFor(() => expect(sync.obsHeight).toHaveBeenCalledWith('robot', false, 0.1));
    expect(sync.obsStop).toHaveBeenCalledWith('robot', false);
  });
});

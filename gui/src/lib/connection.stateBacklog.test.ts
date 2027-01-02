import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({ robot: [] as number[], pdu: [] as number[], joy: 0 }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ owner: null, myIp: null }), setState: () => {}, subscribe: () => () => {} } }));
vi.mock('@/store/telemetry', () => ({
  useTelemetry: { getState: () => ({ applyRobotState: (n: number) => h.robot.push(n), applyPduState: (n: number) => h.pdu.push(n) }), setState: () => {} },
  noteMotionLink: () => {}, noteJoyUnstable: () => {},
}));
vi.mock('@/lib/simEngine', () => ({ simEngine: { active: false } }));
vi.mock('./robotState', () => ({
  SIZEOF: { ROBOT_STATE: 1, PDU_STATE: 1, DEVICE_STATES: 1, FRONT_FOOT_REF: 1 }, CRUISE_GAIT_IDS: new Set(),
  parseRobotState: (d: ArrayBuffer) => new Uint8Array(d)[3], parsePduState: (d: ArrayBuffer) => new Uint8Array(d)[3],
}));

vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({}), subscribe: () => () => {} } }));
vi.mock('@/store/capability', () => ({ useFeatures: { getState: () => ({}) } }));
vi.mock('@/store/dockView', () => ({ useDockView: { getState: () => ({}) } }));
vi.mock('@/store/visionToggles', () => ({ useVisionToggles: { getState: () => ({ setDockOverride: () => {} }) } }));
vi.mock('./rest', () => ({ rest: {}, actions: {}, HttpError: class {} }));
vi.mock('./commandBus', () => ({ setCommandSender: () => {} }));
vi.mock('./endpoints', () => ({ restBase: () => '' }));
vi.mock('./auth', () => ({ robotAuth: () => ({}) }));
vi.mock('./connectionRoute', () => ({ routeDetail: () => '', readStats: async () => ({}) }));
vi.mock('./rtcPeer', () => ({ RTCPeerConnection: class {}, RTCSessionDescription: class {} }));
vi.mock('./desktopBridge', () => ({ isDesktop: () => false }));
vi.mock('./demoFlag', () => ({ isDemo: () => false, demoDriver: () => undefined }));
vi.mock('./gait', () => ({ gait: {}, RL_GAIT: new Set() }));
vi.mock('./remoteIce', () => ({ modeField: () => '', resolveIceServers: () => [] }));
vi.mock('./robotTlsPlatform', () => ({ robotTlsPlatform: { probe: async () => ({ kind: 'down' }), engage: async () => {}, block: () => {}, kept: () => false, base: () => undefined } }));

import { connection } from './connection';

const c = connection as unknown as { onMotionState(d: ArrayBuffer): void; onJoyLink(): void; teardownPc(): void };
const frame = (id: number, v: number) => new Uint8Array([0x4d, 0x53, id, v]).buffer;

beforeEach(() => { vi.useFakeTimers(); h.robot = []; h.pdu = []; });
afterEach(() => { vi.runOnlyPendingTimers(); vi.useRealTimers(); vi.restoreAllMocks(); });

describe('밀린 로봇 상태', () => {
  it('한꺼번에 밀려 온 상태는 종류마다 마지막 것만 한 번 쓴다', () => {
    for (let i = 1; i <= 50; i++) { c.onMotionState(frame(1, i)); c.onMotionState(frame(7, i)); }
    vi.advanceTimersByTime(20);
    expect(h).toMatchObject({ robot: [50], pdu: [50] });
  });
  it('안 밀리면 온 것을 다 쓴다', () => {
    for (let i = 1; i <= 3; i++) { c.onMotionState(frame(1, i)); vi.advanceTimersByTime(50); }
    expect(h.robot).toEqual([1, 2, 3]);
  });
  it('조이스틱 링크 표시는 미루지 않는다', () => {
    const joy = vi.spyOn(c, 'onJoyLink').mockImplementation(() => {});
    c.onMotionState(frame(34, 0));
    expect(joy).toHaveBeenCalledTimes(1);
  });
  it('끊은 뒤에는 그 로봇의 밀린 상태를 쓰지 않는다', () => {
    c.onMotionState(frame(1, 9));
    c.teardownPc();
    vi.advanceTimersByTime(20);
    expect(h.robot).toEqual([]);
  });
});

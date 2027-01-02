import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';

const h = vi.hoisted(() => ({ demo: false, logs: [] as string[], order: [] as string[], dropWaiting: vi.fn() }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({
  owner: null, myIp: null, setIp: () => {}, setConnError: () => {}, setConn: () => {}, applyHealth: () => {},
  setOwnership: () => {}, pushLog: (l: { msg: string }) => { h.logs.push(l.msg); },
}), setState: () => {}, subscribe: () => () => {} } }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: { getState: () => ({ setSensorLayout: () => {} }), setState: () => {} }, noteMotionLink: () => {} }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({}), subscribe: () => () => {} } }));
vi.mock('@/store/capability', () => ({ useFeatures: { getState: () => ({ clearFeatures: () => {} }) } }));
vi.mock('@/store/dockView', () => ({ useDockView: { getState: () => ({}) } }));
vi.mock('@/store/visionToggles', () => ({ useVisionToggles: { getState: () => ({ setDockOverride: () => {} }) } }));
vi.mock('@/lib/simEngine', () => ({ simEngine: { active: false, intercept: () => null } }));
vi.mock('./robotState', () => ({ parseRobotState: () => null, parseDeviceStates: () => null, parsePduState: () => null, SIZEOF: {}, CRUISE_GAIT_IDS: new Set() }));
vi.mock('./rest', () => ({
  rest: { version: () => new Promise(() => {}), getOwnership: () => new Promise(() => {}) }, actions: {}, dropWaiting: h.dropWaiting,
  HttpError: class extends Error { status: number; constructor(status: number, m: string) { super(m); this.status = status; } },
}));
vi.mock('./commandBus', () => ({ setCommandSender: () => {} }));
vi.mock('./endpoints', () => ({ restBase: (ip: string) => `http://${ip}:8080` }));
vi.mock('./auth', () => ({ robotAuth: () => ({ Authorization: 'Basic test' }) }));
vi.mock('./connectionRoute', () => ({ routeDetail: () => '', readStats: async () => ({}) }));
vi.mock('./rtcPeer', () => ({ RTCPeerConnection: class {}, RTCSessionDescription: class {} }));
vi.mock('./demoFlag', () => ({ isDemo: () => h.demo, demoDriver: () => (h.demo ? { rest: () => ({}) } : undefined) }));
vi.mock('./gait', () => ({ gait: {}, RL_GAIT: {} }));
vi.mock('./remoteIce', () => ({ modeField: () => '', resolveIceServers: () => [] }));
vi.mock('./robotTlsPlatform', () => ({ robotTlsPlatform: { probe: async () => ({ kind: 'down' }), engage: async () => {}, block: () => {}, kept: () => false, base: () => undefined } }));

import { connection } from './connection';
import { remote, type RemoteNet } from '@/modules/registry';

type Dc = { readyState: string; send: (s: string) => void } | null;
const c = connection as unknown as {
  connect: (ip: string) => void; disconnect: () => void; open: () => Promise<void>; sendMotion: (name: string) => void;
  dcCommand: (method: string, path: string) => Promise<unknown>;
  estopDc: Dc; commandDc: Dc; cmdPending: Map<string, unknown>; cmdTimer: unknown; onCommandResponse: (s: string) => void;
};
const NO_ANSWER = 'E-Stop 전송 실패 — 응답 없음. 물리 E-Stop을 사용하세요';
const CLOSED = 'E-Stop 전송 실패 — 채널이 닫혀 있습니다. 물리 비상정지를 사용하세요';

type Post = { url: string; init: RequestInit; answer: (status: number, body?: string) => void };
const posts: Post[] = [];
const robotHttp = (url: string, init: RequestInit) => new Promise<Response>((resolve) => {
  h.order.push('http');
  posts.push({ url, init, answer: (status, body = '{"cmd":"estop","status":"accepted"}') => resolve(new Response(body, { status })) });
});
const dead = (name: string) => ({ readyState: 'open', send: vi.fn((_: string) => { h.order.push(name); }) });
const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);
let command: ReturnType<typeof dead>;

beforeEach(() => {
  vi.useFakeTimers();
  vi.stubGlobal('fetch', vi.fn(robotHttp));
  c.open = async () => {};
  c.connect('10.0.0.1');
  c.cmdPending.clear();
  c.cmdTimer = null;
  c.estopDc = dead('estop'); c.commandDc = command = dead('command');
  posts.length = 0; h.logs.length = 0; h.order.length = 0; h.dropWaiting.mockClear();
});
afterEach(() => {
  h.demo = false; remote.net = undefined;
  c.estopDc = null; c.commandDc = null;
  c.disconnect();
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

describe('E-STOP — 채널이 열려 보여도 죽었으면 HTTP 로 로봇에 닿는다', () => {
  it('누른 그 자리에서 두 채널에 이어 HTTP 로도 보낸다 — 로봇이 답하면 되풀이도 그치고 실패를 알리지 않는다', async () => {
    c.sendMotion('estop');
    expect(h.order).toEqual(['estop', 'command', 'http']);
    expect(posts[0].url).toBe('http://10.0.0.1:8080/api/motion/command');
    expect(posts[0].init).toMatchObject({ method: 'POST', body: '{"cmd":"estop"}', headers: { Authorization: 'Basic test' } });
    posts[0].answer(200);
    await wait(20_000);
    expect(h.order).toEqual(['estop', 'command', 'http']);
    expect(h.logs).toEqual([]);
  });

  it('답이 없으면 1초마다 다시 보낸다 — 8초에 그쳐 실패를 알리고 그 뒤로는 아무것도 안 나간다', async () => {
    c.sendMotion('estop');
    await wait(3000);
    expect(posts.length).toBe(4);
    await wait(6000);
    expect(h.logs).toEqual([NO_ANSWER]);
    expect(posts.every((p) => p.init.signal?.aborted)).toBe(true);
    const sent = h.order.length;
    await wait(20_000);
    expect(h.order.length).toBe(sent);
  });

  it('command 채널이 먼저 답하면 HTTP 를 거둔다', async () => {
    c.sendMotion('estop');
    c.onCommandResponse(JSON.stringify({ id: JSON.parse(command.send.mock.calls[0][0]).id, status: 200, body: {} }));
    await wait(20_000);
    expect(posts.length).toBe(1);
    expect(posts[0].init.signal?.aborted).toBe(true);
    expect(h.logs).toEqual([]);
  });

  it.each([
    [401, '{"error":"unauthorized"}'], [404, '{"error":"not found"}'], [200, '<html>다른 장비</html>'], [200, '{}'],
  ])('HTTP 답이 %i %s 이면 닿은 것으로 치지 않는다 — 채널 쪽은 종전대로 되풀이하고 8초에 실패를 알린다', async (status, body) => {
    c.sendMotion('estop');
    posts[0].answer(status, body);
    await wait(2500);
    expect(h.order.filter((x) => x === 'command').length).toBe(3);
    await wait(6500);
    expect(h.logs).toEqual([NO_ANSWER]);
  });

  it('요청이 그 자리에서 던져도 채널로는 나간다', async () => {
    vi.stubGlobal('fetch', vi.fn(() => { throw new TypeError('Invalid URL'); }));
    c.sendMotion('estop');
    await wait(1500);
    expect(h.order).toEqual(['estop', 'command', 'command']);
  });

  it('1초째 답이 없을 때만 멎은 조회를 걷는다 — 연결 자리를 다 잡고 있으면 E-STOP 이 줄을 선다', async () => {
    c.sendMotion('estop');
    await wait(900);
    expect(h.dropWaiting).not.toHaveBeenCalled();
    await wait(100);
    expect(h.dropWaiting).toHaveBeenCalledTimes(1);
    posts[1].answer(200);
    await wait(5000);
    expect(h.dropWaiting).toHaveBeenCalledTimes(1);
  });

  it('앱이 얼었다 깨어나면 묵은 E-STOP 을 새로 보내지 않는다 — 그새 다시 세운 로봇이 주저앉는다', async () => {
    c.dcCommand('GET', '/api/x').catch(() => {});
    await wait(300);
    c.sendMotion('estop');
    await wait(900);
    vi.setSystemTime(Date.now() + 60_000);
    await wait(5000);
    expect(posts.length).toBe(1);
    expect(h.logs).toEqual([NO_ANSWER]);
  });

  it('끊거나 다른 로봇으로 바꾸면 그 자리에서 그친다 — 새 로봇으로 가지 않는다', async () => {
    c.sendMotion('estop');
    c.disconnect();
    await wait(5000);
    expect(posts.length).toBe(1);
    expect(posts[0].init.signal?.aborted).toBe(true);
    c.connect('10.0.0.1');
    c.sendMotion('estop');
    c.connect('10.0.0.2');
    await wait(5000);
    expect(posts.map((p) => p.url)).toEqual(Array(2).fill('http://10.0.0.1:8080/api/motion/command'));
  });

  it('원격·데모·안 붙어 있을 때는 HTTP 로 보내지 않는다', async () => {
    remote.net = { active: () => true } as unknown as RemoteNet;
    c.sendMotion('estop');
    await wait(3000);
    expect(h.order).toContain('estop');
    remote.net = undefined; h.demo = true;
    c.sendMotion('estop');
    h.demo = false;
    c.disconnect();
    c.sendMotion('estop');
    await wait(3000);
    expect(posts).toEqual([]);
  });

  it('두 채널이 다 닫혀 있어도 HTTP 로는 나간다 — 닫혔다는 알림은 종전대로 바로 뜬다', async () => {
    c.estopDc = null; c.commandDc = null;
    c.sendMotion('estop');
    expect(h.logs).toEqual([CLOSED]);
    posts[0].answer(200);
    await wait(20_000);
    expect(h.logs).toEqual([CLOSED]);
    expect(posts.length).toBe(1);
  });
});

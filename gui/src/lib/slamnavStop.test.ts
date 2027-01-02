import { afterEach, beforeEach, expect, it, vi } from 'vitest';

type Env = { id: string; path: string; body: { msg_id?: string } };
const h = vi.hoisted(() => ({
  conn: 'connected', simulating: false, answers: true, httpOk: true,
  peer: [] as string[], ends: [] as (() => void)[],
  dcs: {} as Record<string, any>, viaDc: [] as any[], viaHttp: [] as { url: string; method?: string; body: any }[],
}));
vi.mock('./rtcPeer', () => ({
  RTCSessionDescription: class {},
  RTCPeerConnection: class {
    iceGatheringState = 'complete'; signalingState = 'have-local-offer'; connectionState = 'connected'; localDescription = { sdp: 'offer' };
    createDataChannel(name: string) { return (h.dcs[name] = { readyState: 'connecting', send: () => {} }); }
    async createOffer() { return {}; }
    async setLocalDescription() {}
    async setRemoteDescription() {}
    close() {}
  },
}));
vi.mock('./auth', () => ({ robotAuth: () => ({ Authorization: 'Basic x' }) }));
vi.mock('./endpoints', () => ({ slamnavBase: (ip: string) => `https://${ip}:8082` }));
vi.mock('./demoFlag', () => ({ isDemo: () => false }));
vi.mock('./remoteIce', () => ({}));
vi.mock('@/lib/installId', () => ({ installId: () => 'x', installIdReady: Promise.resolve() }));
vi.mock('./robotTunnel', () => ({ attachPortTunnel: () => {} }));
vi.mock('./rest', () => ({
  fetchWithin: async (url: string) => {
    h.peer.push(url.split('/').pop()!);
    if (url.endsWith('/hangup')) await new Promise<void>((r) => { h.ends.push(r); setTimeout(r, 1500); });
    return { status: 200, json: async () => ({ sdp: 'answer' }) };
  },
  robotFetch: async (url: string, init: RequestInit = {}) => {
    h.viaHttp.push({ url, method: init.method, body: JSON.parse(String(init.body)) });
    if (!h.httpOk) throw new TypeError('Failed to fetch');
    return { ok: true, status: 200, json: async () => ({ status: 'ok' }) };
  },
}));
vi.mock('./connection', () => ({ connection: { secured: async () => true }, NEGOTIATE_MS: 20_000, HANGUP_MAX_MS: 1500 }));
vi.mock('./simEngine', () => ({ simEngine: { get active() { return h.simulating; } } }));
vi.mock('./i18n', () => ({ t: (s: string) => s }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ conn: h.conn, ip: 'robot', visionIp: '' }), subscribe: () => () => {} } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({}) } }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => false, demoMode: {} }));

import { mount } from '@/testing/miniReact';
import { slamCmd, useSlamnav, useSlamnavSession } from './slamnav';

let screen: ReturnType<typeof mount>;
async function openPopover() {
  screen = mount(() => useSlamnavSession(true));
  await vi.advanceTimersByTimeAsync(0);
  const dc = h.dcs.command;
  if (!dc) return;
  dc.readyState = 'open';
  dc.send = (s: string) => {
    const env: Env = JSON.parse(s);
    h.viaDc.push(env);
    if (h.answers) dc.onmessage({ data: JSON.stringify({ id: env.id, status: 200, body: { status: 'ok' } }) });
  };
  dc.onopen();
}

beforeEach(() => {
  vi.useFakeTimers();
  Object.assign(h, { conn: 'connected', simulating: false, answers: true, httpOk: true, peer: [], ends: [], dcs: {}, viaDc: [], viaHttp: [] });
  useSlamnav.setState({ lastError: undefined });
});
afterEach(async () => { screen.unmount(); await vi.advanceTimersByTimeAsync(20_000); vi.useRealTimers(); });

it.each(['/api/estop', '/api/task/cancel', '/api/schedule/stop', '/api/task/pause'])('채널이 열려 보이지만 죽었으면 %s 가 HTTP 로 로봇에 닿는다', async (path) => {
  h.answers = false;
  await openPopover();
  const p = slamCmd(path);
  await vi.advanceTimersByTimeAsync(100);
  expect(h.viaHttp).toEqual([{ url: `https://robot:8082${path}`, method: 'POST', body: { msg_id: h.viaDc[0].id } }]);
  expect(await p).toBe(true);
});

it('채널이 없어도(로봇 연결이 끊긴 화면) HTTP 로는 보낸다', async () => {
  h.conn = 'reconnecting';
  await openPopover();
  expect(await slamCmd('/api/estop')).toBe(true);
  expect(h.viaHttp.map((r) => r.url)).toEqual(['https://robot:8082/api/estop']);
});

it('HTTP 가 막힌 망에서는 채널 답으로 됐다고 본다', async () => {
  h.httpOk = false;
  await openPopover();
  expect(await slamCmd('/api/estop')).toBe(true);
  expect(useSlamnav.getState().lastError).toBeUndefined();
});

it('둘 다 안 닿으면 실패를 남긴다', async () => {
  h.httpOk = false; h.answers = false;
  await openPopover();
  const p = slamCmd('/api/estop');
  await vi.advanceTimersByTimeAsync(9000);
  expect(await p).toBe(false);
  expect(useSlamnav.getState().lastError).toMatchObject({ path: '/api/estop', error: '로봇이 응답하지 않습니다' });
});

it('세우는 명령이 아니면 채널로만 — 죽은 채널의 출발을 다른 길로 내보내지 않는다', async () => {
  h.answers = false;
  await openPopover();
  const p = slamCmd('/api/task/resume');
  await vi.advanceTimersByTimeAsync(9000);
  expect(await p).toBe(false);
  expect(h.viaHttp).toEqual([]);
});

it('물리 시뮬 중에는 어느 길로도 로봇에 보내지 않는다', async () => {
  await openPopover();
  h.simulating = true;
  expect(await slamCmd('/api/estop')).toBe(false);
  expect([...h.viaDc, ...h.viaHttp]).toEqual([]);
});

it('닫았다 바로 다시 열면 앞 끊기(hangup)의 답이 온 뒤에 새 offer 를 보낸다 — 같은 clientId 라 늦게 닿은 끊기가 새 세션을 걷는다', async () => {
  await openPopover();
  expect(h.peer).toEqual(['offer']);
  screen.unmount();
  for (let i = 0; i < 300 && !h.ends.length; i++) await vi.advanceTimersByTimeAsync(100);
  await openPopover();
  expect(h.peer).toEqual(['offer', 'hangup']);
  h.ends[0]();
  await vi.advanceTimersByTimeAsync(0);
  expect(h.peer).toEqual(['offer', 'hangup', 'offer']);
});

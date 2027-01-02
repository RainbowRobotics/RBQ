import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';

const h = vi.hoisted(() => {
  class FakePc {
    iceGatheringState = 'complete';
    localDescription = { sdp: 'v=0' };
    connectionState = 'new';
    addEventListener() {}
    removeEventListener() {}
    addTransceiver() { return {}; }
    createDataChannel() { return {}; }
    async createOffer() { return { sdp: 'v=0\r\n' }; }
    async setLocalDescription() {}
    async setRemoteDescription() {}
    close() {}
  }
  return { FakePc, remote: false, secured: true, offer: { status: 200, body: {} as unknown }, sent: [] as string[] };
});
vi.mock('@/lib/auth', () => ({ robotAuth: () => ({ Authorization: 'Basic test' }) }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/endpoints', () => ({ streamerBase: () => '/streamer' }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ webrtcToken: '', audio: { robotSpk: 0, robotMic: 0 } }), subscribe: () => () => {} } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ isMine: true }), subscribe: () => () => {} } }));
vi.mock('@/lib/spectating', () => ({ waitRoleKnown: async () => {} }));
vi.mock('@/lib/pointcloud', () => ({ attachPointcloudChannel: () => {}, resetAllClouds: () => {} }));
vi.mock('@/lib/elevationMap', () => ({ attachElevationChannel: () => {} }));
vi.mock('@/lib/wallMap', () => ({ attachWallmapChannel: () => {} }));
vi.mock('@/lib/commandBus', async (orig) => ({ ...(await orig<object>()), setStreamerCommandSender: () => {}, setVisionRequestSender: () => {} }));
vi.mock('@/lib/visionStateDc', () => ({ handleVisionStateFrame: () => {} }));
vi.mock('@/store/telemetry', () => ({ noteVisionLink: () => {} }));
vi.mock('@/lib/connectionRoute', () => ({ inboundVideoFromStats: () => null, readStats: () => [] }));
vi.mock('@/lib/videoKeyframe', () => ({ setKeyframeProbe: () => {} }));
vi.mock('./simEngine', () => ({ simEngine: {} }));
vi.mock('./videoStale', () => ({ armVideoStaleClear: () => {}, cancelVideoStaleClear: () => {} }));
vi.mock('./rest', () => ({ rest: {}, fetchWithin: (u: string, i: RequestInit | undefined, ms: number) => Promise.race([fetch(u, i), new Promise<never>((_, no) => setTimeout(() => no(new Error('응답 없음')), ms))]) }));
vi.mock('./robotTunnel', () => ({ attachPortTunnel: () => {} }));
vi.mock('@/lib/remoteIce', () => ({ resolveIceServers: async () => [] }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => h.remote }));
vi.mock('@/lib/installId', () => ({ installId: () => 'test', installIdReady: Promise.resolve() }));
vi.mock('./connection', () => ({ connection: { secured: vi.fn(async () => h.secured), resecureAfterFailure: vi.fn() }, NEGOTIATE_MS: 20000, HANGUP_MAX_MS: 1500 }));

import { webrtcClient } from './webrtcClient.web';
import { connection } from './connection';

beforeEach(() => {
  vi.useFakeTimers();
  h.sent.length = 0; h.remote = false; h.secured = true; h.offer = { status: 200, body: {} };
  vi.mocked(connection.resecureAfterFailure).mockClear();
  vi.stubGlobal('RTCPeerConnection', h.FakePc);
  vi.stubGlobal('fetch', vi.fn(async (url: string) => {
    h.sent.push(url);
    const { status, body } = url.endsWith('/api/webrtc/offer') ? h.offer : { status: 200, body: {} };
    return { ok: status < 400, status, headers: { get: () => 'application/json' }, json: async () => body };
  }));
});
afterEach(async () => { webrtcClient.disconnect(); await vi.advanceTimersByTimeAsync(1500); vi.unstubAllGlobals(); vi.useRealTimers(); });

describe('웹 영상 피어 — 지문 판정(R14)·막힌 포트 재판정(R10)', () => {
  it('web_video_offer_waits_for_judgement', async () => {
    h.secured = false;
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
    await vi.advanceTimersByTimeAsync(1000);
    expect(vi.mocked(connection.secured)).toHaveBeenCalledWith('10.0.0.1');
    expect(vi.mocked(connection.secured).mock.calls.length).toBeGreaterThanOrEqual(2);
    expect(h.sent.some((u) => u.endsWith('/api/webrtc/offer'))).toBe(false);
  });

  it('web_video_tls_refused_rejudges', async () => {
    h.offer = { status: 502, body: { error: 'tls-refused' } };
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
    expect(h.sent.filter((u) => u.endsWith('/api/webrtc/offer')).length).toBe(1);
    expect(connection.resecureAfterFailure).toHaveBeenCalledWith('10.0.0.1');
    expect(connection.resecureAfterFailure).toHaveBeenCalledTimes(1);
  });

  it('web_video_plain_upstream_failure_does_not_rejudge', async () => {
    h.offer = { status: 502, body: { error: 'upstream ECONNREFUSED' } };
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
    expect(connection.resecureAfterFailure).not.toHaveBeenCalled();
  });
});

it('원격이면 끊기(hangup)를 보내지 않는다 — 로봇에 안 닿고 비번 실린 요청만 샌다. 직접 연결은 보낸다', async () => {
  const hangups = () => h.sent.filter((x) => x.endsWith('/api/webrtc/hangup')).length;
  webrtcClient.connect('10.0.0.1');
  await vi.advanceTimersByTimeAsync(0);
  h.sent.length = 0; h.remote = true;
  webrtcClient.disconnect();
  expect(hangups()).toBe(0);
  h.remote = false;
  webrtcClient.disconnect();
  expect(hangups()).toBe(1);
});

describe('끊은 뒤 다시 붙을 때 — 같은 clientId 라 늦게 닿은 끊기(hangup)가 새 세션을 걷는다', () => {
  let ends: (() => void)[];
  const offers = () => h.sent.filter((x) => x.endsWith('/api/webrtc/offer')).length;
  const start = async () => {
    ends = [];
    (webrtcClient as unknown as { ip: string }).ip = '';
    vi.stubGlobal('fetch', vi.fn(async (url: string) => {
      h.sent.push(url);
      if (url.endsWith('/hangup')) await new Promise<void>((r) => { ends.push(r); });
      return { ok: true, status: 200, headers: { get: () => 'application/json' }, json: async () => ({}) };
    }));
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
  };

  it('끊은 적이 없으면 바로 offer 를 보낸다', async () => {
    await start();
    expect(ends).toHaveLength(0);
    expect(offers()).toBe(1);
  });
  it('앞 끊기의 답이 다 온 뒤에 새 offer 를 보낸다', async () => {
    await start();
    webrtcClient.disconnect();
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(300);
    expect([ends.length, offers()]).toEqual([2, 1]);
    ends[1]();
    await vi.advanceTimersByTimeAsync(0);
    expect(offers()).toBe(1);
    ends[0]();
    await vi.advanceTimersByTimeAsync(0);
    expect(offers()).toBe(2);
  });
  it('끊기 답이 안 와도 1.5초면 offer 를 보낸다', async () => {
    await start();
    webrtcClient.disconnect();
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(1499);
    expect(offers()).toBe(1);
    await vi.advanceTimersByTimeAsync(1);
    expect(offers()).toBe(2);
  });
});

describe('스트리머가 거절한 명령', () => {
  it('로봇이 준 까닭과 경로가 오류 문구에 있다 — 화면은 문구만 본다', async () => {
    const c = webrtcClient as unknown as { cmdDc: unknown; onCmdResponse(data: string): void };
    let id = '';
    c.cmdDc = { readyState: 'open', send: (s: string) => { id = JSON.parse(s).id; } };
    const answer = async (status: number, body: object) => {
      const p = webrtcClient.streamerCommand('PUT', '/api/x', {}).catch((e: unknown) => e);
      c.onCmdResponse(JSON.stringify({ id, status, body }));
      const e = (await p) as Error & { status: number; body: object };
      return { message: e.message, status: e.status, body: e.body };
    };
    const body = { status: 'error', error: 'not recording' };
    expect(await answer(409, body)).toEqual({ message: '/api/x → command status 409 (not recording)', status: 409, body });
    expect((await answer(404, {})).message).toBe('/api/x → command status 404');
    c.cmdDc = null;
  });
});

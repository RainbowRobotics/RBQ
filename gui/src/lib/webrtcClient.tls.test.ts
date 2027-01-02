import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';

const h = vi.hoisted(() => {
  class FakePc {
    iceGatheringState = 'complete';
    localDescription = { sdp: 'v=0' };
    connectionState = 'new';
    signalingState = 'stable';
    addEventListener() {}
    removeEventListener() {}
    addTransceiver() { return { sender: h.sender = {
      track: null as unknown, swaps: 0,
      async replaceTrack(t: unknown) { this.swaps++; await new Promise((ok) => setTimeout(ok, 1)); this.track = t; },
    } }; }
    createDataChannel() { return {}; }
    async createOffer() { return { sdp: 'v=0' }; }
    async setLocalDescription() {}
    async setRemoteDescription() {}
    close() {}
  }
  return { FakePc, remote: false, secured: true, sent: [] as { url: string; auth: boolean }[],
    granted: false, answer: {}, offerMs: 0, sender: null as { track: unknown; swaps: number; replaceTrack(t: unknown): Promise<void> } | null };
});
vi.mock('react-native', () => ({ Platform: { OS: 'android' }, PermissionsAndroid: {
  check: async () => h.granted, request: async () => { h.granted = true; return 'granted'; }, PERMISSIONS: {}, RESULTS: { GRANTED: 'granted' },
} }));
vi.mock('react-native-webrtc', () => ({ RTCPeerConnection: h.FakePc, RTCSessionDescription: class {}, mediaDevices: {
  getUserMedia: async () => { await new Promise((ok) => setTimeout(ok, 5)); const mic = { id: Math.random(), enabled: true, stop() {} }; return { getAudioTracks: () => [mic] }; },
} }));
vi.mock('expo-device', () => ({ isDevice: true }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/auth', () => ({ robotAuth: () => ({ Authorization: 'Basic test' }) }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ webrtcToken: '', audio: { robotSpk: 0, robotMic: 0 } }), subscribe: () => () => {} } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ isMine: true, myIp: '10.0.0.5', visionIp: '' }), subscribe: () => () => {} } }));
vi.mock('@/lib/spectating', () => ({ waitRoleKnown: async () => {} }));
vi.mock('@/lib/pointcloud', () => ({ attachPointcloudChannel: () => {}, resetAllClouds: () => {} }));
vi.mock('@/lib/elevationMap', () => ({ attachElevationChannel: () => {} }));
vi.mock('@/lib/wallMap', () => ({ attachWallmapChannel: () => {} }));
vi.mock('@/lib/commandBus', async (orig) => ({ ...(await orig<object>()), setStreamerCommandSender: () => {}, setVisionRequestSender: () => {} }));
vi.mock('@/lib/visionStateDc', () => ({ handleVisionStateFrame: () => {} }));
vi.mock('@/store/telemetry', () => ({ noteVisionLink: () => {} }));
vi.mock('@/lib/remoteIce', () => ({ modeField: () => ({}), resolveIceServers: async () => [], routeKey: () => (h.remote ? 'remote' : 'lan') }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => h.remote }));
vi.mock('@/lib/installId', () => ({ installId: () => 'test', installIdReady: Promise.resolve() }));
vi.mock('./rest', () => ({ rest: {}, fetchWithin: (u: string, i: RequestInit | undefined, ms: number) => Promise.race([fetch(u, i), new Promise<never>((_, no) => setTimeout(() => no(new Error('응답 없음')), ms))]) }));
vi.mock('./connection', () => ({ connection: { secured: vi.fn(async () => h.secured), resecureFor: vi.fn() }, NEGOTIATE_MS: 20000, HANGUP_MAX_MS: 1500 }));
vi.mock('./robotTunnel', () => ({ attachPortTunnel: () => {} }));
vi.mock('@/lib/connectionRoute', () => ({ inboundVideoFromStats: () => null, routeDetail: () => ({}), readStats: () => [] }));
vi.mock('@/lib/videoKeyframe', () => ({ setKeyframeProbe: () => {} }));
vi.mock('@/lib/iosAudioSession', () => ({ iosAudioSession: { arm: () => {}, setEnabled: () => {} } }));
vi.mock('./simEngine', () => ({ simEngine: {} }));
vi.mock('./videoStale', () => ({ armVideoStaleClear: () => {}, cancelVideoStaleClear: () => {} }));
vi.mock('./robotTlsPlatform', () => ({ robotTlsPlatform: { base: () => undefined } }));

import { webrtcClient } from './webrtcClient';
import { connection } from './connection';

const plainAuth = (host: string) => h.sent.filter((x) => x.url.startsWith(`http://${host}:`) && x.auth);

beforeEach(() => {
  vi.useFakeTimers();
  h.sent.length = 0; h.remote = false; h.secured = true; h.granted = false; h.answer = {}; h.offerMs = 0;
  vi.stubGlobal('fetch', vi.fn(async (url: string, init?: { headers?: Record<string, string> }) => {
    h.sent.push({ url, auth: !!init?.headers?.Authorization });
    if (h.offerMs) await new Promise((ok) => setTimeout(ok, h.offerMs));
    return { ok: true, status: 200, json: async () => h.answer };
  }));
});
afterEach(async () => { webrtcClient.disconnect(); await vi.advanceTimersByTimeAsync(1500); vi.unstubAllGlobals(); vi.useRealTimers(); });

describe('영상 피어 — 판정 안 된 :8081 로 비번이 평문으로 안 나간다(R14)', () => {
  it('video_retry_sends_no_plain_auth_to_untouched_8081', async () => {
    h.secured = false;
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
    await vi.advanceTimersByTimeAsync(1000);
    await vi.advanceTimersByTimeAsync(2000);
    expect(vi.mocked(connection.secured).mock.calls.length).toBeGreaterThanOrEqual(3);
    expect(h.sent.filter((x) => x.url.endsWith('/api/webrtc/hangup')).length).toBeGreaterThanOrEqual(2);
    expect(plainAuth('10.0.0.1')).toEqual([]);
    expect(h.sent.some((x) => x.url.endsWith('/api/webrtc/offer'))).toBe(false);
  });

  it('video_hangup_skipped_in_remote', async () => {
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
    h.sent.length = 0;
    h.remote = true;
    webrtcClient.disconnect();
    expect(h.sent.filter((x) => x.url.endsWith('/api/webrtc/hangup'))).toEqual([]);
  });
});

describe('영상 offer 실패 뒤 재판정(F3 — 네이티브 expo/fetch 는 TypeError 가 아니다)', () => {
  const offerFails = async (err: Error) => {
    vi.mocked(connection.resecureFor).mockClear();
    vi.stubGlobal('fetch', vi.fn(async (url: string) => {
      if (url.endsWith('/api/webrtc/offer')) throw err;
      return { ok: true, status: 200, json: async () => ({}) };
    }));
    webrtcClient.connect('10.0.0.1');
    await vi.advanceTimersByTimeAsync(0);
    await vi.advanceTimersByTimeAsync(10);
  };

  it('TypeError → resecureFor', async () => {
    await offerFails(new TypeError('Network request failed'));
    expect(connection.resecureFor).toHaveBeenCalledTimes(1);
  });
  it('expo 식 Error(fetch failed: …SSLHandshakeException…) → resecureFor', async () => {
    await offerFails(new Error('fetch failed: javax.net.ssl.SSLHandshakeException: Trust anchor for certification path not found'));
    expect(connection.resecureFor).toHaveBeenCalledTimes(1);
  });
  it('취소(expo 식 aborted) → 재판정 안 함', async () => {
    await offerFails(new Error('fetch failed: The operation was aborted.'));
    expect(connection.resecureFor).not.toHaveBeenCalled();
  });
});

describe('끊은 뒤 다시 붙을 때 — 같은 clientId 라 늦게 닿은 끊기(hangup)가 새 세션을 걷는다', () => {
  let ends: (() => void)[];
  const offers = () => h.sent.filter((x) => x.url.endsWith('/api/webrtc/offer')).length;
  const start = async () => {
    ends = [];
    (webrtcClient as unknown as { ip: string }).ip = '';
    vi.stubGlobal('fetch', vi.fn(async (url: string) => {
      h.sent.push({ url, auth: false });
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

describe('영상 피어 — 붙는 중에 켠 마이크가 붙은 채로 남는다', () => {
  const speak = async () => {
    const done = webrtcClient.setSpeak(true);
    await vi.advanceTimersByTimeAsync(100);
    expect(await done).toBe('ok');
    expect(h.sender?.track).toMatchObject({ enabled: true });
  };
  beforeEach(() => { h.answer = { sdp: 'v=0' }; });

  it('다시 붙는 중에 켜도', async () => {
    h.granted = true;
    webrtcClient.connect('10.0.0.6');
    await speak();
  });
  it('소등 중에 끊겨 새로 붙어도 앞 연결의 소등이 새 연결을 건드리지 않는다', async () => {
    h.granted = true;
    webrtcClient.connect('10.0.0.8');
    await vi.advanceTimersByTimeAsync(0);
    const old = h.sender;
    webrtcClient.disconnect();
    webrtcClient.connect('10.0.0.9');
    await vi.advanceTimersByTimeAsync(100);
    expect(h.sender).not.toBe(old);
    expect(h.sender?.swaps).toBe(2);
  });
  it('켜기를 기다리는 사이 새로 붙어도 새 연결이 다 붙은 뒤에 켠다', async () => {
    h.granted = true;
    webrtcClient.connect('10.0.0.8');
    await vi.advanceTimersByTimeAsync(0);
    const done = webrtcClient.setSpeak(true);
    webrtcClient.disconnect();
    h.offerMs = 30;
    webrtcClient.connect('10.0.0.9');
    await vi.advanceTimersByTimeAsync(200);
    expect(await done).toBe('ok');
    expect(h.sender?.track).toMatchObject({ enabled: true });
  });
  it('마이크를 여는 사이 새로 붙어도 새 연결에 켠다', async () => {
    h.granted = true;
    webrtcClient.connect('10.0.0.8');
    await vi.advanceTimersByTimeAsync(100);
    const done = webrtcClient.setSpeak(true);
    await vi.advanceTimersByTimeAsync(2);
    webrtcClient.disconnect();
    h.offerMs = 30;
    webrtcClient.connect('10.0.0.9');
    await vi.advanceTimersByTimeAsync(200);
    expect(await done).toBe('ok');
    expect(h.sender?.track).toMatchObject({ enabled: true });
  });
  it('마이크 권한을 처음 허용해 새로 붙어도', async () => {
    webrtcClient.connect('10.0.0.7');
    await vi.advanceTimersByTimeAsync(100);
    await speak();
  });
});

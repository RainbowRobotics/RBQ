import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

type Track = { id: string; enabled: boolean; stopped: boolean; stop(): void };
const h = vi.hoisted(() => {
  const s = { tracks: [] as Track[], pcs: [] as { sender: { track: Track | null } }[], mic: [] as (() => void)[], quickMic: false, granted: true, dialog: [] as (() => void)[], answer: Promise.resolve() };
  let last: Promise<unknown> = Promise.resolve();
  const native = <T>(job: () => T): Promise<T> => { const done = last.then(() => new Promise((r) => setTimeout(r))).then(job); last = done; return done; };
  class FakeDc { readyState = 'connecting'; onopen?: () => void; send() {} }
  class FakePc {
    iceGatheringState = 'complete'; connectionState = 'new'; signalingState = 'stable'; localDescription = { sdp: 'v=0' };
    dcs: FakeDc[] = [];
    sender = { track: null as Track | null, replaceTrack: (t: Track | null) => native(() => { this.sender.track = t; }) };
    constructor() { s.pcs.push(this); }
    addEventListener() {}
    removeEventListener() {}
    addTransceiver() { return { sender: this.sender }; }
    createDataChannel() { const d = new FakeDc(); this.dcs.push(d); return d; }
    async createOffer() { return { sdp: 'v=0\r\n' }; }
    async setLocalDescription() {}
    async setRemoteDescription() { for (const d of this.dcs) { d.readyState = 'open'; d.onopen?.(); } }
    close() {}
  }
  const openMic = () => {
    const t: Track = { id: `t${s.tracks.length + 1}`, enabled: true, stopped: false, stop() { t.stopped = true; } };
    s.tracks.push(t);
    return { getAudioTracks: () => [t] };
  };
  const getUserMedia = () => (s.quickMic ? native(openMic) : new Promise((res) => s.mic.push(() => res(openMic()))));
  return { s, FakePc, getUserMedia };
});
vi.mock('react-native', () => ({
  Platform: { OS: 'android' },
  PermissionsAndroid: {
    PERMISSIONS: { RECORD_AUDIO: 'mic' }, RESULTS: { GRANTED: 'granted' },
    check: async () => h.s.granted,
    request: async () => { if (!h.s.granted) await new Promise<void>((r) => h.s.dialog.push(r)); h.s.granted = true; return 'granted'; },
  },
}));
vi.mock('react-native-webrtc', () => ({ RTCPeerConnection: h.FakePc, RTCSessionDescription: class {}, mediaDevices: { getUserMedia: h.getUserMedia } }));
vi.mock('expo-device', () => ({ isDevice: true }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, demoDriver: () => null }));
vi.mock('@/lib/auth', () => ({ robotAuth: () => ({}) }));
vi.mock('@/lib/endpoints', () => ({ streamerBase: () => 'http://robot:8081' }));
vi.mock('@/lib/resolveEndpoints', () => ({ resolveEndpoints: (ip: string) => ({ vision: ip }) }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ webrtcToken: '', audio: { robotSpk: 0, robotMic: 0 }, setAudio: () => {}, gcsMicId: '' }) } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '10.0.0.1', visionIp: '', isMine: true, myIp: '10.0.0.5' }), subscribe: () => () => {} } }));
vi.mock('@/lib/spectating', () => ({ waitRoleKnown: async () => {} }));
vi.mock('@/lib/pointcloud', () => ({ attachPointcloudChannel: () => {}, resetAllClouds: () => {} }));
vi.mock('@/lib/elevationMap', () => ({ attachElevationChannel: () => {} }));
vi.mock('@/lib/wallMap', () => ({ attachWallmapChannel: () => {} }));
vi.mock('@/lib/visionStateDc', () => ({ handleVisionStateFrame: () => {} }));
vi.mock('@/store/telemetry', () => ({ noteVisionLink: () => {} }));
vi.mock('@/lib/remoteIce', () => ({ modeField: () => ({}), resolveIceServers: async () => [], routeKey: () => 'lan' }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => false }));
vi.mock('@/lib/installId', () => ({ installId: () => 'test', installIdReady: Promise.resolve() }));
vi.mock('./rest', () => ({ rest: {}, fetchWithin: async () => { await h.s.answer; return { ok: true, status: 200, headers: { get: () => 'application/json' }, json: async () => ({ sdp: 'v=0' }) }; } }));
vi.mock('./connection', () => ({ connection: { secured: async () => true, resecureFor: () => {}, resecureAfterFailure: () => {} }, NEGOTIATE_MS: 20000, HANGUP_MAX_MS: 1500 }));
vi.mock('./robotTunnel', () => ({ attachPortTunnel: () => {} }));
vi.mock('@/lib/connectionRoute', () => ({ inboundVideoFromStats: () => null, routeDetail: () => ({}), readStats: () => [] }));
vi.mock('@/lib/videoKeyframe', () => ({ setKeyframeProbe: () => {} }));
vi.mock('@/lib/iosAudioSession', () => ({ iosAudioSession: { arm: () => {}, setEnabled: () => {} } }));
vi.mock('./simEngine', () => ({ simEngine: {} }));
vi.mock('./videoStale', () => ({ armVideoStaleClear: () => {}, cancelVideoStaleClear: () => {} }));

let client: (typeof import('./webrtcClient'))['webrtcClient'];
let ptt: (typeof import('./ptt'))['ptt'];
let usePtt: (typeof import('./ptt'))['usePtt'];

const settle = async () => { for (let i = 0; i < 12; i++) await new Promise((r) => setTimeout(r)); };
const allow = async () => { while (h.s.mic.length) { h.s.mic.shift()!(); await settle(); } };
const press = async () => { void ptt.startSpeak(); await settle(); };
const release = async () => { ptt.stopSpeak(); await settle(); };
const open = (t: Track | null | undefined) => !!t && t.enabled && !t.stopped;
const live = () => open(h.s.pcs.at(-1)?.sender.track);
const openMics = () => h.s.tracks.filter(open).length;

async function start(web: boolean) {
  vi.resetModules();
  if (web) vi.doMock('@/lib/webrtcClient', () => import('./webrtcClient.web')); else vi.doUnmock('@/lib/webrtcClient');
  Object.assign(h.s, { tracks: [], pcs: [], mic: [], quickMic: false, dialog: [], answer: Promise.resolve() });
  vi.stubGlobal('RTCPeerConnection', h.FakePc);
  vi.stubGlobal('navigator', { mediaDevices: { getUserMedia: h.getUserMedia } });
  ({ webrtcClient: client } = await import('@/lib/webrtcClient'));
  ({ ptt, usePtt } = await import('./ptt'));
  client.connect('10.0.0.1');
  await settle();
  await allow();
}
beforeEach(() => { h.s.granted = true; });
afterEach(() => { client.disconnect(); vi.unstubAllGlobals(); });

describe.each([['웹·데스크탑', true], ['안드로이드', false]])('워키토키 — %s', (_n, web) => {
  beforeEach(() => start(web));

  it('마이크가 켜지는 동안 떼고 다시 눌러 말한 뒤 떼면 꺼진다', async () => {
    await press();
    await release();
    await press();
    await allow();
    expect(live()).toBe(true);
    expect(usePtt.getState().speaking).toBe(true);
    await release();
    expect(live()).toBe(false);
    expect(openMics()).toBe(0);
  });

  it('영상이 아직 붙는 중에 눌렀다 떼고 다시 눌러 말한 뒤 떼면 꺼진다', async () => {
    let answer = () => {};
    h.s.answer = new Promise<void>((r) => { answer = r; });
    client.disconnect();
    client.connect('10.0.0.1');
    await settle();
    await press();
    await release();
    await press();
    answer();
    await settle();
    await allow();
    expect(live()).toBe(true);
    await release();
    expect(live()).toBe(false);
    expect(openMics()).toBe(0);
  });

  it('영상이 붙기를 기다리며 처음 누른 말도 로봇으로 간다', async () => {
    let answer = () => {};
    h.s.answer = new Promise<void>((r) => { answer = r; });
    h.s.quickMic = true;
    client.disconnect();
    client.connect('10.0.0.1');
    await settle();
    await press();
    answer();
    await settle();
    expect(usePtt.getState().speaking).toBe(true);
    expect(live()).toBe(true);
    await release();
    expect(openMics()).toBe(0);
  });

  it('마이크를 얻는 사이 떼고 연결도 끊으면 받은 마이크를 끈다', async () => {
    await press();
    await release();
    client.disconnect();
    await allow();
    expect(openMics()).toBe(0);
  });

  it('마이크가 켜지기 전에 떼고 끝이면 켜지지 않는다', async () => {
    await press();
    await release();
    await allow();
    expect(live()).toBe(false);
    expect(openMics()).toBe(0);
    expect(usePtt.getState().speaking).toBe(false);
  });

  it.each([['끊긴 동안', true], ['다시 붙은 뒤에', false]])('마이크를 얻는 사이 영상이 끊겨 %s 받은 마이크는 남기지 않고, 붙은 연결에서 다시 켠다', async (_w, early) => {
    await press();
    client.disconnect();
    if (early) await allow();
    client.connect('10.0.0.1');
    await settle();
    await allow();
    expect(live()).toBe(true);
    expect(usePtt.getState()).toMatchObject({ speaking: true, error: null });
    expect(openMics()).toBe(1);
    await release();
    expect(openMics()).toBe(0);
  });
});

describe('워키토키 — 안드로이드 첫 사용', () => {
  it('권한 창에 가려 손을 떼고, 허용한 뒤 다시 붙는 동안 또 눌러 말해도 떼면 꺼진다', async () => {
    h.s.granted = false;
    await start(false);
    await press();
    await release();
    h.s.dialog.splice(0).forEach((f) => f());
    await settle();
    await press();
    await allow();
    expect(live()).toBe(true);
    await release();
    expect(live()).toBe(false);
    expect(openMics()).toBe(0);
  });

  it('내 마이크 녹음을 켜며 권한을 처음 허용하면, 다시 붙은 연결로 소리가 간다', async () => {
    h.s.granted = false;
    await start(false);
    h.s.quickMic = true;
    const started = ptt.setCapture(true);
    await settle();
    h.s.dialog.splice(0).forEach((f) => f());
    await settle();
    expect(await started).toBe('ok');
    expect(live()).toBe(true);
    await ptt.setCapture(false);
    expect(openMics()).toBe(0);
  });
});

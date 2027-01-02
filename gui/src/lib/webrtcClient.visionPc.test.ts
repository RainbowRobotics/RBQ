import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

const MOTION = '192.168.0.10';
const VISION = '192.168.0.11';

const h = vi.hoisted(() => {
  class FakeDc { readyState = 'connecting'; onopen?: () => void; onclose?: () => void; constructor(public label: string) {} send() {} }
  class FakePc {
    iceGatheringState = 'complete'; connectionState = 'new'; signalingState = 'stable'; localDescription = { sdp: 'v=0' };
    dcs: FakeDc[] = [];
    constructor() { s.pcs.push(this); }
    addEventListener() {}
    removeEventListener() {}
    addTransceiver() { return { sender: { track: null } }; }
    createDataChannel(label: string) { const d = new FakeDc(label); this.dcs.push(d); return d; }
    async createOffer() { return { sdp: 'v=0\r\n' }; }
    async setLocalDescription() {}
    async setRemoteDescription() { this.connectionState = 'connected'; for (const d of this.dcs) { d.readyState = 'open'; d.onopen?.(); } }
    close() {}
  }
  const s = { visionIp: '', pcs: [] as FakePc[], sent: [] as string[], askedOwner: [] as string[] };
  return { s, FakePc };
});
vi.mock('react-native', () => ({ Platform: { OS: 'android' }, PermissionsAndroid: { check: async () => false, PERMISSIONS: {} } }));
vi.mock('react-native-webrtc', () => ({ RTCPeerConnection: h.FakePc, RTCSessionDescription: class {}, mediaDevices: {} }));
vi.mock('expo-device', () => ({ isDevice: true }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/auth', () => ({ robotAuth: () => ({}) }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ webrtcToken: '', audio: { robotSpk: 0, robotMic: 0 } }) } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: MOTION, visionIp: h.s.visionIp, isMine: true, setOwnership: () => {} }), subscribe: () => () => {} } }));
vi.mock('@/lib/spectating', () => ({ waitRoleKnown: async () => {} }));
vi.mock('@/lib/pointcloud', () => ({ attachPointcloudChannel: () => {}, resetAllClouds: () => {} }));
vi.mock('@/lib/elevationMap', () => ({ attachElevationChannel: () => {} }));
vi.mock('@/lib/wallMap', () => ({ attachWallmapChannel: () => {} }));
vi.mock('@/lib/visionStateDc', () => ({ handleVisionStateFrame: () => {} }));
vi.mock('@/store/telemetry', () => ({ noteVisionLink: () => {} }));
vi.mock('@/lib/remoteIce', () => ({ modeField: () => ({}), resolveIceServers: async () => [], routeKey: () => 'lan' }));
vi.mock('@/modules/registry', () => ({ remote: {}, remoteActive: () => false }));
vi.mock('@/lib/installId', () => ({ installId: () => 'test', installIdReady: Promise.resolve() }));
vi.mock('./rest', () => ({
  rest: { getOwnership: async (ip: string) => { h.s.askedOwner.push(ip); return { IsOwner: true }; } },
  fetchWithin: async (url: string) => { h.s.sent.push(url); return { ok: true, status: 200, headers: { get: () => 'application/json' }, json: async () => ({ sdp: 'v=0' }) }; },
}));
vi.mock('./connection', () => ({ connection: { secured: async () => true, resecureFor: () => {}, resecureAfterFailure: () => {} }, NEGOTIATE_MS: 20000, HANGUP_MAX_MS: 1500 }));
vi.mock('./robotTunnel', () => ({ attachPortTunnel: () => {} }));
vi.mock('@/lib/connectionRoute', () => ({ inboundVideoFromStats: () => null, routeDetail: () => ({}), readStats: () => [] }));
vi.mock('@/lib/videoKeyframe', () => ({ setKeyframeProbe: () => {} }));
vi.mock('@/lib/iosAudioSession', () => ({ iosAudioSession: { arm: () => {}, setEnabled: () => {} } }));
vi.mock('./simEngine', () => ({ simEngine: {} }));
vi.mock('./videoStale', () => ({ armVideoStaleClear: () => {}, cancelVideoStaleClear: () => {} }));
vi.mock('./robotTlsPlatform', () => ({ robotTlsPlatform: { base: () => undefined } }));

const OFFER = `https://${VISION}:8081/api/webrtc/offer`;
const settle = () => vi.advanceTimersByTimeAsync(0);
let client: (typeof import('./webrtcClient'))['webrtcClient'];

describe.each([['웹·데스크탑', true], ['안드로이드', false]])('비전 PC 가 따로인 로봇의 영상 — %s', (_n, web) => {
  beforeEach(async () => {
    vi.useFakeTimers();
    vi.resetModules();
    Object.assign(h.s, { visionIp: VISION, pcs: [], sent: [], askedOwner: [] });
    vi.stubGlobal('RTCPeerConnection', h.FakePc);
    client = (await (web ? import('./webrtcClient.web') : import('./webrtcClient'))).webrtcClient as typeof client;
  });
  afterEach(() => { client.disconnect(); vi.unstubAllGlobals(); vi.useRealTimers(); });

  it('카메라 화면과 워키토키가 번갈아 불러도 끊고 다시 붙지 않는다', async () => {
    client.connect(VISION);
    await settle();
    client.connect(MOTION);
    await settle();
    client.ensureConnected(VISION);
    await settle();
    client.ensureConnected(MOTION);
    await settle();
    expect(h.s.sent).toEqual([OFFER]);
    expect(h.s.pcs).toHaveLength(1);
  });

  it('비전 주소가 바뀌면 다시 붙는다', async () => {
    h.s.visionIp = '';
    client.connect(MOTION);
    await settle();
    h.s.visionIp = VISION;
    client.connect(MOTION);
    await settle();
    expect(h.s.sent.filter((u) => u.endsWith('/offer'))).toEqual([`https://${MOTION}:8081/api/webrtc/offer`, OFFER]);
  });

  it('로봇이 영상을 끊어 다시 붙을 때 제어권은 모션 PC 에 묻는다', async () => {
    client.connect(VISION);
    await settle();
    h.s.pcs[0].dcs.find((d) => d.label === 'vision-state')!.onclose!();
    await vi.advanceTimersByTimeAsync(1000);
    expect(h.s.pcs).toHaveLength(2);
    expect(h.s.askedOwner).toEqual([MOTION]);
  });
});

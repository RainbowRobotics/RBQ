import { describe, it, expect, vi, beforeEach } from 'vitest';

const calls: string[] = [];
const peer = vi.hoisted(() => ({ mic: false, result: 'ok', gate: null as Promise<void> | null, ready: () => {} }));
vi.mock('@/lib/webrtcClient', () => ({
  webrtcClient: {
    get hasMic() { return peer.mic; },
    setSpeak: async (on: boolean) => {
      calls.push(`mic:${on}`);
      if (on && peer.gate) await peer.gate;
      peer.mic = on && peer.result === 'ok';
      return on ? peer.result : 'ok';
    },
    ensureConnected: () => {},
    setListenGate: () => {},
  },
}));
vi.mock('@/lib/commandBus', () => ({
  streamerCommand: async (_m: string, path: string, body: any) => { calls.push(`${path.split('/').pop()}:${body?.state ?? ''}`); return {}; },
  onStreamerCommandReady: (fn: () => void) => { peer.ready = fn; },
}));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, demoDriver: () => null }));
vi.mock('@/lib/resolveEndpoints', () => ({ resolveEndpoints: () => ({ vision: '1.2.3.4' }) }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '1.2.3.4', visionIp: '' }) } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ audio: {}, setAudio: () => {} }) } }));

import { ptt, usePtt } from '@/lib/ptt';

describe('ptt — 녹음 캡처와 워키토키 분리', () => {
  beforeEach(() => { calls.length = 0; });

  it('녹음 중 워키토키를 눌렀다 떼도 마이크는 녹음이 끝날 때까지 켜져 있다', async () => {
    await ptt.setCapture(true);
    expect(calls).toEqual(['ptt_talk:stop', 'mic:true']);
    await ptt.startSpeak();
    ptt.stopSpeak();
    await Promise.resolve();
    expect(calls).toEqual(['ptt_talk:stop', 'mic:true', 'ptt_talk:start', 'ptt_talk:stop']);
    await ptt.setCapture(false);
    expect(calls.at(-1)).toBe('mic:false');
  });

  it('녹음이 없으면 워키토키를 뗄 때 마이크가 꺼진다', async () => {
    await ptt.startSpeak();
    ptt.stopSpeak();
    await Promise.resolve();
    expect(calls).toEqual(['ptt_talk:start', 'mic:true', 'ptt_talk:stop', 'mic:false']);
  });
});

describe('영상 연결이 끊겼다 다시 붙었을 때(webrtcClient 가 마이크를 버린다)', () => {
  const settle = () => new Promise((r) => setTimeout(r));
  const reconnect = async () => { peer.mic = false; calls.length = 0; peer.ready(); await settle(); };
  beforeEach(() => { calls.length = 0; peer.result = 'ok'; peer.gate = null; });

  it('녹음 중이면 마이크를 다시 붙인다 — 뒤쪽이 소리 없이 담기지 않게', async () => {
    await ptt.setCapture(true);
    await reconnect();
    expect(calls).toEqual(['status:', 'ptt_talk:stop', 'mic:true']);
    expect(peer.mic).toBe(true);
    await ptt.setCapture(false);
    expect(peer.mic).toBe(false);
  });

  it('워키토키를 누르고 있으면 누름도 다시 알린다 — 로봇은 끊긴 기기를 안 누른 것으로 본다', async () => {
    await ptt.startSpeak();
    await reconnect();
    expect(calls).toEqual(['status:', 'ptt_talk:start', 'mic:true']);
    peer.result = 'unavailable';
    await reconnect();
    expect(usePtt.getState()).toMatchObject({ speaking: false, error: 'unavailable' });
    ptt.stopSpeak();
  });

  it('첫 누름이 연결을 기다리는 중에 채널이 열려도 마이크를 두 번 켜지 않는다', async () => {
    let open = () => {};
    peer.gate = new Promise((r) => { open = r; });
    const p = ptt.startSpeak();
    peer.ready();
    open();
    await p; await settle();
    expect(calls.filter((c) => c === 'mic:true')).toHaveLength(1);
    expect(usePtt.getState().speaking).toBe(true);
    ptt.stopSpeak();
  });

  it('붙는 중에 눌렀다 떼고 바로 다시 눌러도 누르는 동안만 켜져 있다', async () => {
    let open = () => {};
    peer.gate = new Promise((r) => { open = r; });
    void ptt.startSpeak();
    ptt.stopSpeak();
    void ptt.startSpeak();
    open();
    await settle();
    expect(peer.mic).toBe(true);
    ptt.stopSpeak();
    await settle();
    expect(peer.mic).toBe(false);
  });

  it('아무것도 안 쓰면 마이크를 건드리지 않는다', async () => {
    await reconnect();
    expect(calls).toEqual(['status:']);
  });
});

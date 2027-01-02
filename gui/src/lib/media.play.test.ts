import { beforeEach, describe, expect, it, vi } from 'vitest';

vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: { ensureConnected: () => {}, hasMic: false } }));
vi.mock('@/lib/auth', () => ({ robotAuth: () => ({}), reportAuthFailure: () => {} }));
vi.mock('@/lib/endpoints', () => ({ restBase: () => '', streamerBase: () => '' }));
vi.mock('@/lib/robotTunnel', () => ({ RemoteUnsupportedError: class extends Error {}, tunnelReady: () => true, viaRemote: () => false }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, demoDriver: () => undefined }));
vi.mock('@/lib/assetBytes', () => ({ assetBytes: async () => new ArrayBuffer(0) }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '10.0.0.1', visionIp: '' }) } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ audio: {}, setAudio: () => {} }) } }));
vi.mock('@/components/DoneToast', () => ({}));

import { setStreamerCommandSender } from './commandBus';
import { media, useMedia } from './media';
import { usePtt } from './ptt';

const SIREN = { path: 'library/siren-police-r2.wav', mtime: 0, size: 44 + 96000 * 3 };
const DOG = { ...SIREN, path: 'library/dog-r2.wav' };

const robot = {
  playing: false, path: '', old: false, deaf: false, sent: [] as string[],
  stop() { this.playing = false; this.path = ''; },
  start(path: string) { this.playing = true; this.path = path; },
  async answer(method: string, path: string, body?: any) {
    const what = `${path.split('/').pop()}${body?.state ? `:${body.state}` : ''}`;
    if (method === 'PUT') robot.sent.push(what);
    if (robot.deaf) { await new Promise((r) => setTimeout(r, 8000)); throw new Error(`${path} — 스트리머 command 응답 없음(8s)`); }
    if (path === '/api/audio/play') { if (body.state === 'stop') robot.stop(); else robot.start(body.path); }
    if (robot.old && method === 'GET') throw new Error('404');
    const audio = { output: 'robot', recording: false, playing: robot.playing, playing_path: robot.path };
    await new Promise((r) => setTimeout(r, 20));
    return { status: 'ok', ...(robot.old ? {} : { audio }) };
  },
  connect() { setStreamerCommandSender((m, p, b) => robot.answer(m, p, b)); },
  leave(othersLeft = false) { setStreamerCommandSender(null); if (!othersLeft) robot.stop(); },
};
const shown = () => useMedia.getState().playingPath;
const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);
const press = async (f = SIREN, loop = true) => { const p = media.play(f, loop).then(() => 'ok', (e: Error) => e.message); await wait(50); return p; };

beforeEach(async () => {
  vi.useFakeTimers();
  Object.assign(robot, { playing: false, path: '', old: false, deaf: false });
  robot.connect();
  await wait(100);
  useMedia.setState({ playingPath: null });
  robot.sent.length = 0;
});

describe('로봇이 스스로 멈추면 앱도 정지로 바뀌고, 한 번 누르면 바로 다시 난다', () => {
  const again = async () => {
    robot.sent.length = 0;
    await press();
    expect(robot.sent).toEqual(['play']);
    expect(robot.path).toBe(SIREN.path);
    expect(shown()).toBe(SIREN.path);
  };

  it('반복 30 분 상한', async () => {
    await press();
    await wait(60_000);
    expect(shown()).toBe(SIREN.path);
    robot.stop();
    await wait(5100);
    expect(shown()).toBeNull();
    await again();
  });

  it('무선이 끊겨 마지막 기기가 빠졌다가 다시 붙음', async () => {
    await press();
    robot.leave();
    await wait(3000);
    robot.connect();
    await wait(100);
    expect(shown()).toBeNull();
    await again();
  });

  it('기본 경고음(파일이 아니다)이 끼어듦', async () => {
    await press();
    robot.start('');
    await wait(5100);
    expect(shown()).toBeNull();
    await again();
  });

  it('멈춘 뒤에는 로봇에 더 묻지 않는다', async () => {
    await press();
    robot.stop();
    await wait(5100);
    const asked = vi.spyOn(robot, 'answer');
    await wait(60_000);
    expect(asked).not.toHaveBeenCalled();
  });
});

describe('정지는 로봇이 멈춘 뒤에 보인다', () => {
  it('응답이 없으면 [정지] 가 남고, 다시 누르면 멈춘다', async () => {
    await press();
    robot.deaf = true;
    const p = press();
    await wait(8000);
    expect(await p).toContain('응답 없음');
    expect(robot.path).toBe(SIREN.path);
    expect(shown()).toBe(SIREN.path);
    robot.deaf = false;
    expect(await press()).toBe('ok');
    expect([robot.playing, shown()]).toEqual([false, null]);
  });

  it('한 번만 트는 소리는 정지가 실패해도 다 끝나면 내려간다(상태를 모르는 옛 로봇)', async () => {
    robot.old = true;
    await press(SIREN, false);
    robot.deaf = true;
    const p = press();
    await wait(8000);
    await p;
    expect(shown()).toBeNull();
  });
});

describe('로봇 상태를 따라간다', () => {
  it('다른 기기가 튼 소리도 보이고, 그 소리가 끝나면 내려간다', async () => {
    robot.leave();
    robot.start(DOG.path);
    robot.connect();
    await wait(100);
    expect(shown()).toBe(DOG.path);
    robot.stop();
    await wait(5100);
    expect(shown()).toBeNull();
  });

  it('틀기 전에 받아 둔 상태가 방금 튼 표시를 지우지 않는다', async () => {
    robot.connect();
    await press();
    expect(shown()).toBe(SIREN.path);
    usePtt.setState({ speaking: true });
    expect(shown()).toBe(SIREN.path);
    await wait(60_000);
    expect(shown()).toBe(SIREN.path);
  });

  it('상태를 알려 주지 않는 옛 로봇이면 종전 그대로', async () => {
    robot.old = true;
    await press();
    await wait(60_000);
    expect(shown()).toBe(SIREN.path);
    await press();
    expect([robot.sent, shown()]).toEqual([['play', 'play:stop'], null]);
  });
});

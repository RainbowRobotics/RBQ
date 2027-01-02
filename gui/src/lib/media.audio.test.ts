import { beforeEach, describe, expect, it, vi } from 'vitest';

const robot = vi.hoisted(() => ({ path: '', file: '', size: 44, mic: 'ok', puts: [] as string[], ready: [] as (() => void)[] }));
const audio = () => ({ output: 'robot', input: 'robot', recording: robot.path !== '', recording_path: robot.path });
vi.mock('@/lib/rest', () => ({ rest: {
  audioRecord: async (_ip: string, state: string, source = '') => {
    robot.puts.push(`${state}:${source}`);
    const done = robot.path;
    robot.path = state === 'start' ? `20261228/${source}_20261228_130003.wav` : '';
    return { path: robot.path || done, audio: audio() };
  },
  videoRecordStatus: async () => ({ recording: false }),
  mediaList: async () => { const path = robot.path || robot.file; return { files: path ? [{ path, size: robot.size, mtime: 1 }] : [] }; },
} }));
vi.mock('@/lib/commandBus', () => ({
  streamerCommand: async (_m: string, path: string) => (path === '/api/audio/status' ? { audio: audio() } : {}),
  onStreamerCommandReady: (fn: () => void) => { robot.ready.push(fn); },
  whenStreamerReady: async () => true,
}));
vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: { hasMic: false, setSpeak: async (on: boolean) => { robot.puts.push(`mic:${on}`); return on ? robot.mic : 'ok'; }, ensureConnected: () => {}, setListenGate: () => {} } }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, demoDriver: () => null }));
vi.mock('@/lib/assetBytes', () => ({ assetBytes: async () => new ArrayBuffer(0) }));
vi.mock('@/lib/viewRecord', () => ({ stop3dFrames: () => {}, resume3dFrames: async () => {} }));
vi.mock('@/lib/vision', () => ({ ptz: {} }));
vi.mock('@/store/viewport', () => ({ useViewport: { getState: () => ({}) } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '10.0.0.1', visionIp: '' }) } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ audio: {}, setAudio: () => {} }) } }));
import { media, useMedia } from './media';
import { ptt, usePtt } from './ptt';

const poll = async () => { ptt.refreshStatus(); await vi.advanceTimersByTimeAsync(10); };
const shown = () => useMedia.getState();
const elapsed = () => (Date.now() - shown().recordingSince) / 1000;

beforeEach(() => {
  vi.useFakeTimers({ now: 1_800_000_000_000 });
  Object.assign(robot, { path: '', file: '', size: 44, mic: 'ok' });
  usePtt.setState({ status: null });
  useMedia.setState({ recordingPath: null, recordingSince: 0, recordingSource: 'uplink' });
  robot.puts.length = 0;
});

describe('앱을 다시 켰을 때 로봇이 이미 녹음 중이면', () => {
  it('녹음 중 표시와 지금까지의 길이가 나오고 한 번에 멈춘다', async () => {
    Object.assign(robot, { path: '20261228/mic_20261228_130003.wav', size: 44 + 82 * 96000 });
    robot.ready.forEach((fn) => fn());
    await vi.advanceTimersByTimeAsync(10);
    expect(shown()).toMatchObject({ recordingPath: robot.path, recordingSource: 'uplink' });
    expect(Math.abs(elapsed() - 82)).toBeLessThan(1);
    await media.stopRecord();
    expect(robot.puts.filter((p) => !p.startsWith('mic:'))).toEqual(['stop:']);
    usePtt.setState({ speaking: false });
    await poll();
    expect(shown().recordingPath).toBeNull();
  });

  it('내 마이크 녹음이었어도 묻지 않고 마이크를 켜지 않는다', async () => {
    robot.path = '20261228/uplink_20261228_130003.wav';
    await poll();
    expect(shown()).toMatchObject({ recordingPath: robot.path, recordingSource: 'uplink' });
    expect(robot.puts).not.toContain('mic:true');
  });
});

it('다른 기기가 녹음 중인 걸 모른 채 녹음 단추를 누르면 새로 시작하지 않고 그 녹음을 이어받는다', async () => {
  await poll();
  robot.path = '20261228/mic_20261228_162008.wav';
  await media.startRecord('uplink');
  await vi.advanceTimersByTimeAsync(10);
  expect(robot.puts).toEqual([]);
  expect(shown()).toMatchObject({ recordingPath: robot.path, recordingResumed: true });
});

it('마이크를 못 열어 되돌린 녹음은 녹음 중으로 남지 않는다', async () => {
  robot.mic = 'denied';
  await expect(media.startRecord('uplink')).rejects.toThrow();
  usePtt.setState({ speaking: false });
  await poll();
  expect(shown().recordingPath).toBeNull();
  expect(robot.path).toBe('');
});

it('로봇이 스스로 끝낸 녹음은 표시를 내린다', async () => {
  await media.startRecord('mic');
  expect(shown().recordingPath).toBe(robot.path);
  await vi.advanceTimersByTimeAsync(4000);
  robot.path = '';
  await poll();
  expect(shown().recordingPath).toBeNull();
});

it('오디오 창을 닫아 두어도 로봇이 끝낸 녹음은 몇 초 안에 표시를 내린다', async () => {
  await media.startRecord('mic');
  robot.path = '';
  await vi.advanceTimersByTimeAsync(6000);
  expect(shown().recordingPath).toBeNull();
});

it('30분이 되어 로봇이 끝낸 녹음은 까닭을 알린다 — 그 전에 끝난 것은 알리지 않는다', async () => {
  for (const [min, msg] of [[10, undefined], [30, '30분이 되어 녹음을 마쳤습니다']] as const) {
    useMedia.setState({ lastShot: null });
    await media.startRecord('mic');
    await vi.advanceTimersByTimeAsync(min * 60_000);
    robot.path = '';
    await vi.advanceTimersByTimeAsync(6000);
    expect(shown().recordingPath).toBeNull();
    expect(shown().lastShot?.msg).toBe(msg);
  }
});

it('다른 기기의 녹음이 끝나면 목록을 다시 읽는다 — 안 읽으면 시작할 때 크기로 0:00 이 남는다', async () => {
  robot.path = '20261228/mic_20261228_130003.wav';
  await poll();
  await vi.advanceTimersByTimeAsync(4000);
  Object.assign(robot, { file: robot.path, path: '', size: 44 + 13 * 96000 });
  await poll();
  expect(shown().recordingPath).toBeNull();
  expect(shown().lists.audio.files).toMatchObject([{ path: robot.file, size: robot.size }]);
});

it('다른 기기가 새 녹음을 시작하면 내 마이크를 닫고 새 녹음을 보여 준다 — 안 닫으면 내 소리가 남의 녹음에 섞인다', async () => {
  await media.startRecord('uplink');
  robot.path = '20261228/uplink_20261228_131500.wav';
  await poll();
  expect(robot.puts).not.toContain('mic:false');
  await vi.advanceTimersByTimeAsync(4000);
  await poll();
  expect(robot.puts).toContain('mic:false');
  expect(shown()).toMatchObject({ recordingPath: robot.path, recordingResumed: true });
  expect(elapsed()).toBeLessThan(1);
});

import { beforeEach, describe, expect, it, vi } from 'vitest';

const rest = vi.hoisted(() => ({ videoRecord: vi.fn(), videoRecordStatus: vi.fn(), videoRecordFrame: vi.fn(async () => ({})), mediaList: vi.fn(async () => ({ files: [] as unknown[] })) }));
vi.mock('@/lib/rest', () => ({ rest }));
const disk = vi.hoisted(() => new Map<string, string>());
vi.mock('@/lib/fileKv', () => ({ fileBackedStorage: { getItem: async (k: string) => disk.get(k) ?? null, setItem: async (k: string, v: string) => void disk.set(k, v) } }));
vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: { ensureConnected: () => {} } }));
const robot = vi.hoisted(() => ({ ip: '10.0.0.1', isMine: true }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => robot } }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/assetBytes', () => ({ assetBytes: async () => new ArrayBuffer(0) }));
vi.mock('@/lib/ptt', () => ({ ptt: { setCapture: async () => 'ok' }, usePtt: { subscribe: () => () => {} }, applyAudioReadback: () => {} }));
vi.mock('@/components/DoneToast', () => ({}));
import { commandRefused, setStreamerCommandSender } from './commandBus';
import { media, useMedia, videoFiles } from './media';
import { registerFrameGrabber, stop3dFrames } from './viewRecord';

beforeEach(() => {
  vi.useFakeTimers();
  rest.mediaList.mockClear();
  useMedia.setState({ videoSince: 0, videoBusy: false, lastShot: null });
  registerFrameGrabber(async () => 'jpeg');
});

describe('로봇의 녹화 상태 따라가기', () => {
  it('로봇이 스스로 멈추면 5 초 안에 표시를 내리고 이유를 말한다', async () => {
    rest.videoRecordStatus.mockResolvedValue({ recording: false, since: 0, error: 'robot storage is almost full' });
    useMedia.setState({ videoSince: 1000 });
    await vi.advanceTimersByTimeAsync(5000);
    expect(useMedia.getState().videoSince).toBe(0);
    expect(useMedia.getState().lastShot).toMatchObject({ ok: false, sec: 'clip' });
    expect(useMedia.getState().lastShot?.msg).toContain('저장 공간');
    expect(rest.mediaList).toHaveBeenCalledTimes(1);
    rest.videoRecordStatus.mockClear();
    await vi.advanceTimersByTimeAsync(20_000);
    expect(rest.videoRecordStatus).not.toHaveBeenCalled();
  });
  it('로봇의 이유를 영어 그대로 보이지 않는다', async () => {
    for (const error of ['30 minute limit', 'robot storage is almost full', 'no video from the camera', 'video writer ended unexpectedly', 'cannot start the video writer']) {
      rest.videoRecordStatus.mockResolvedValue({ recording: false, since: 0, error });
      useMedia.setState({ videoSince: 1000 });
      await media.syncVideo();
      expect(useMedia.getState().lastShot?.msg).not.toMatch(/[a-z]{3}/);
    }
  });
  it('SDK 나 다른 기기가 시작한 녹화도 녹화 중으로 보인다', async () => {
    rest.videoRecordStatus.mockResolvedValue({ recording: true, since: 5000, seconds: 0 });
    await media.syncVideo();
    expect(useMedia.getState().videoSince).toBe(5000);
  });
  const elapsed = () => (Date.now() - useMedia.getState().videoStart) / 1000;
  it('녹화 시간은 로봇 시계가 앞서거나 뒤져도 맞다', async () => {
    setStreamerCommandSender(async () => ({}));
    for (const skew of [63_000, -63_000, 0]) {
      useMedia.setState({ videoSince: 0 });
      const robotStart = Date.now() + skew;
      rest.videoRecord.mockResolvedValue({ since: robotStart, timestamp: new Date(robotStart).toISOString() });
      await media.toggleVideo();
      expect(Math.abs(elapsed())).toBeLessThan(2);
      rest.videoRecordStatus.mockImplementation(async () => ({ recording: true, since: robotStart, seconds: Math.floor((Date.now() + skew - robotStart) / 1000) }));
      await vi.advanceTimersByTimeAsync(129_000);
      expect(Math.abs(elapsed() - 129)).toBeLessThan(2);
      expect(useMedia.getState().videoSince).toBe(robotStart);
    }
  });
  it('다른 기기가 1 분 전에 시작한 녹화도 1 분부터 센다', async () => {
    rest.videoRecordStatus.mockResolvedValue({ recording: true, since: Date.now() + 63_000 - 60_000, seconds: 60 });
    await media.syncVideo();
    expect(elapsed()).toBe(60);
  });
  it('앱을 새로 켜서 로봇에 붙으면 이미 돌던 녹화가 보인다', async () => {
    setStreamerCommandSender(null);
    rest.videoRecordStatus.mockResolvedValue({ recording: true, since: 5000, seconds: 90 });
    setStreamerCommandSender(async () => ({}));
    await vi.advanceTimersByTimeAsync(0);
    expect(useMedia.getState().videoSince).toBe(5000);
    expect(elapsed()).toBe(90);
  });
  it('초가 잘려 와도 시간이 앞뒤로 흔들리지 않는다', async () => {
    const start = Date.now();
    rest.videoRecordStatus.mockImplementation(async () => ({ recording: true, since: start, seconds: Math.floor((Date.now() - start) / 1000) }));
    await media.syncVideo();
    await vi.advanceTimersByTimeAsync(5900);
    const at = useMedia.getState().videoStart;
    await media.syncVideo();
    expect(useMedia.getState().videoStart).toBe(at);
  });
  it('상태를 모르는 옛 로봇(404)이면 그대로 둔다', async () => {
    rest.videoRecordStatus.mockRejectedValue(new Error('HTTP 404'));
    useMedia.setState({ videoSince: 1000 });
    await vi.advanceTimersByTimeAsync(5000);
    expect(useMedia.getState().videoSince).toBe(1000);
  });
  it('멈춘 직후 로봇이 정리 중인 파일이 있으면 3 초 뒤 다시 받는다 — 길이가 그때 나온다', async () => {
    const file = { path: 'a/ptz_20261223_170000.mp4', mtime: 9, size: 1 };
    rest.mediaList.mockResolvedValueOnce({ files: [{ ...file, recording: true }] }).mockResolvedValueOnce({ files: [{ ...file, duration: 12 }] });
    await media.refresh('clip');
    await vi.advanceTimersByTimeAsync(10_000);
    expect(rest.mediaList).toHaveBeenCalledTimes(2);
    expect(useMedia.getState().lists.clip.files[0].duration).toBe(12);
  });
});

describe('3D 녹화 중에 앱을 다시 켜면', () => {
  const recordThenQuit = async () => {
    setStreamerCommandSender(async () => ({}));
    rest.videoRecord.mockResolvedValue({ since: 7000 });
    await media.toggleVideo();
    stop3dFrames();
    useMedia.setState({ videoSince: 0 });
    rest.videoRecordFrame.mockClear();
  };
  const reopen = async (robot: { since: number; view: number }) => {
    rest.videoRecordStatus.mockResolvedValue({ recording: true, seconds: 20, ...robot });
    await media.syncVideo();
    await vi.advanceTimersByTimeAsync(2000);
    stop3dFrames();
    return rest.videoRecordFrame.mock.calls.length;
  };
  it('3D 가 그려지지 않는 화면에서는 시작하지 않고 어디서 할지 말한다', async () => {
    setStreamerCommandSender(async () => ({}));
    rest.videoRecord.mockClear();
    registerFrameGrabber(async () => null)();
    for (const grab of [null, async () => null, () => new Promise<null>(() => {})]) {
      const off = grab && registerFrameGrabber(grab);
      const r = media.toggleVideo();
      await vi.advanceTimersByTimeAsync(1500);
      expect(await r).toMatchObject({ ok: false, msg: expect.stringContaining('제어 화면') });
      off?.();
    }
    expect(rest.videoRecord).not.toHaveBeenCalled();
    expect(useMedia.getState()).toMatchObject({ videoSince: 0, videoBusy: false });
  });
  it('내가 시작한 녹화면 3D 장면을 이어서 보낸다', async () => {
    await recordThenQuit();
    expect(await reopen({ since: 7000, view: 0 })).toBeGreaterThan(3);
  });
  it('다른 기기가 시작한 녹화엔 보내지 않는다 — 두 화면이 한 파일에 섞인다', async () => {
    await recordThenQuit();
    expect(await reopen({ since: 9000, view: 0 })).toBe(0);
  });
  it('관전 중엔 보내지 않고(로봇이 403 으로 버린다) 제어권을 잡으면 이어서 보낸다', async () => {
    await recordThenQuit();
    robot.isMine = false;
    rest.videoRecordStatus.mockResolvedValue({ recording: true, seconds: 20, since: 7000, view: 0 });
    await media.syncVideo();
    await vi.advanceTimersByTimeAsync(2000);
    expect(rest.videoRecordFrame).not.toHaveBeenCalled();
    robot.isMine = true;
    await vi.advanceTimersByTimeAsync(6000);
    expect(rest.videoRecordFrame).toHaveBeenCalled();
    stop3dFrames();
  });
  it('카메라 녹화엔 보내지 않는다', async () => {
    await recordThenQuit();
    expect(await reopen({ since: 7000, view: 1 })).toBe(0);
  });
});

describe('로봇이 녹화를 거절하면', () => {
  const press = async (since: number, error: string) => {
    setStreamerCommandSender(async () => ({}));
    rest.videoRecord.mockRejectedValue(commandRefused('/api/blackbox_video/record', 409, { status: 'error', error }));
    useMedia.setState({ videoSince: since });
    await media.toggleVideo();
    return useMedia.getState();
  };
  it('정지인데 이미 멈춰 있으면 녹화 중 표시를 내린다', async () => {
    const s = await press(1000, 'not recording');
    expect(s.videoSince).toBe(0);
    expect(s.lastShot).toMatchObject({ ok: false, msg: '이미 녹화가 멈춰 있습니다' });
  });
  it('시작을 거절한 까닭을 사람 말로 보인다', async () => {
    expect((await press(0, 'not enough robot storage — 900 MB free, 1024 MB needed')).lastShot?.msg).toContain('저장 공간이 부족해');
    expect((await press(0, 'PTZ camera is not connected')).lastShot?.msg).toContain('PTZ 카메라가 연결되어 있지');
    expect((await press(0, 'cannot create video folder')).lastShot?.msg).toBe('녹화를 시작하지 못했습니다 — cannot create video folder');
  });
});

describe('videoFiles', () => {
  const f = (name: string, mtime: number, more = {}) => ({ path: `20261223/${name}`, mtime, size: 1, ...more });
  it('옛 로봇은 쓰는 중인 파일을 숨기고, 새 로봇은 표시를 달아 보여 준다', () => {
    const files = [f('old.mp4', 100), f('now.mp4', 9000), f('live.mp4', 9000, { recording: true }), f('done.mp4', 9000, { duration: 3 }), f('a.jpg', 1)];
    expect(videoFiles(files, 8000).map((x) => x.path)).toEqual(['20261223/old.mp4', '20261223/live.mp4', '20261223/done.mp4']);
    expect(videoFiles(files)).toHaveLength(4);
  });
});

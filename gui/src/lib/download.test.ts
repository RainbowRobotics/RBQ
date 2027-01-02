import { describe, it, expect, beforeEach, vi } from 'vitest';

const DIR = 'file:///cache/';
const cache = new Map<string, number>();
const deleted: string[] = [];
type Reply = { cut?: number; total?: number; status?: number };
const replies: Reply[] = [];
const asked: number[] = [];
let size = 0;
const answer = (uri: string, from: number, onProgress?: (p: object) => void) => {
  const { cut, total = 1000, status = from ? 206 : 200 } = replies.shift() ?? {};
  asked.push(from);
  size = cut ?? (status === 206 ? total : from + total);
  cache.set(uri.slice(DIR.length), 100);
  onProgress?.({ totalBytesWritten: size, totalBytesExpectedToWrite: total });
  if (cut !== undefined) throw new Error('unexpected end of stream');
  return { uri, status, headers: status === 206 ? { 'Content-Range': `bytes ${from}-${total - 1}/${total}` } : {} };
};
vi.mock('react-native', () => ({ Platform: { OS: 'android' } }));
vi.mock('expo-file-system/legacy', () => ({
  cacheDirectory: 'file:///cache/',
  readDirectoryAsync: async () => [...cache.keys()],
  getInfoAsync: async (uri: string) => {
    const name = uri.slice(DIR.length);
    return cache.has(name) ? { exists: true, isDirectory: false, uri, modificationTime: cache.get(name), size } : { exists: false };
  },
  deleteAsync: async (uri: string) => { deleted.push(uri); cache.delete(uri.slice(DIR.length)); },
  downloadAsync: async (_url: string, uri: string) => { cache.set(uri.slice(DIR.length), 100); return { uri, status: 200, headers: {} }; },
  createDownloadResumable: (_url: string, uri: string, _o: object, cb: (p: object) => void, from?: string) => ({
    downloadAsync: async () => answer(uri, 0, cb), resumeAsync: async () => answer(uri, Number(from), cb),
  }),
  writeAsStringAsync: async () => {},
}));
vi.mock('expo-file-system', () => ({ File: class {}, FileMode: {} }));
vi.mock('expo-sharing', () => ({ isAvailableAsync: async () => true, shareAsync: async () => {} }));
vi.mock('./auth', () => ({ robotAuth: () => ({}) }));
vi.mock('./rest', () => ({ restBase: () => 'http://r', MEDIA_ROOT: { clip: '/api/media/clip' }, viaRemote: () => false, RemoteUnsupportedError: class {} }));
vi.mock('./robotTunnel', () => ({ tunnelDownload: async () => {}, tunnelReady: () => false }));
vi.mock('./storage', () => ({ ensureFreeSpace: async () => {}, freeBytes: async () => 0 }));
vi.mock('./bbLibrary', () => ({ libPut: async () => {} }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '' }) } }));

import { saveMediaFile } from './download';
import { useMediaDl } from '@/store/mediaDownload';
import { useLogSave } from '@/store/logSave';

describe('지난 저장분 정리 — 공유를 기다리는 파일은 지우지 않는다', () => {
  beforeEach(() => {
    cache.clear(); deleted.length = 0;
    useMediaDl.setState({ share: [] });
    useLogSave.setState({ share: null });
  });

  it('화면 밖에서 차례로 받은 미디어·로그는 다음 받기에 지워지지 않고, 기다리지 않는 옛 것만 지운다', async () => {
    cache.set('media-old.jpg', 1);
    cache.set('blackbox-RBQ10_x.zip', 2);
    cache.set('media-front_1.mp4', 3);
    useLogSave.setState({ share: `${DIR}blackbox-RBQ10_x.zip` });
    useMediaDl.setState({ share: [`${DIR}media-front_1.mp4`] });
    await saveMediaFile('192.168.0.10', 'clip', 'rear_1.mp4', 0, () => false);
    expect(deleted).not.toContain(`${DIR}blackbox-RBQ10_x.zip`);
    expect(deleted).not.toContain(`${DIR}media-front_1.mp4`);
    expect(cache.has('media-rear_1.mp4')).toBe(true);
  });

  it('기다리는 것이 없으면 종전처럼 가장 최근 하나만 남긴다', async () => {
    cache.set('media-a.jpg', 1);
    cache.set('media-b.jpg', 2);
    await saveMediaFile('192.168.0.10', 'clip', 'c.mp4', 0);
    expect(deleted).toEqual([`${DIR}media-a.jpg`]);
  });
});

describe('큰 영상 받기 — 끊기면 이어받는다', () => {
  beforeEach(() => { cache.clear(); replies.length = asked.length = 0; vi.useFakeTimers(); });
  const save = async (onProgress?: (n: number) => void) => {
    const done = saveMediaFile('192.168.0.10', 'clip', 'ptz_1.mp4', 1000, () => false, onProgress).then(() => 'ok', (e) => (e as Error).message);
    await vi.runAllTimersAsync();
    return done;
  };

  it('받은 데서 이어받고 진행을 알린다', async () => {
    replies.push({ cut: 300 }, { cut: 700 });
    const seen: number[] = [];
    expect(await save((n) => seen.push(n))).toBe('ok');
    expect(asked).toEqual([0, 300, 700]);
    expect(seen).toEqual([300, 700, 1000]);
    expect(size).toBe(1000);
  });
  it('이어받기를 모르는 옛 로봇(200)과 그사이 바뀐 파일은 첫 바이트부터 새로', async () => {
    replies.push({ cut: 300 }, { status: 200 });
    expect(await save()).toBe('ok');
    expect(asked).toEqual([0, 300, 0]);
    expect(size).toBe(1000);
    replies.push({ cut: 300 }, { total: 900 }, { total: 900 });
    asked.length = 0;
    expect(await save()).toBe('ok');
    expect(asked).toEqual([0, 300, 0]);
  });
  it('더 못 받는 채 이어지면 그만둔다', async () => {
    replies.push(...Array.from({ length: 9 }, () => ({ cut: 300 })));
    expect(await save()).toBe('unexpected end of stream');
    expect(asked.length).toBeLessThan(8);
  });
});

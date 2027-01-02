import { describe, it, expect, vi, beforeEach, beforeAll } from 'vitest';

const mem = vi.hoisted(() => new Map<string, string>());
vi.mock('@react-native-async-storage/async-storage', () => ({
  default: {
    getItem: async (k: string) => mem.get(k) ?? null,
    setItem: async (k: string, v: string) => { mem.set(k, v); },
    removeItem: async (k: string) => { mem.delete(k); },
  },
}));
vi.mock('@/lib/desktopBridge', () => ({ isDesktop: () => true }));

let fileBackedStorage: typeof import('./fileKv').fileBackedStorage;
beforeAll(async () => { vi.resetModules(); ({ fileBackedStorage } = await import('./fileKv')); });

let file = new Map<string, string>();
let puts: string[] = [];
let getFails = false;
const flush = () => new Promise((r) => setTimeout(r, 0));

beforeEach(() => {
  mem.clear(); file = new Map(); puts = []; getFails = false;
  vi.stubGlobal('fetch', vi.fn(async (url: string, init?: { method?: string; body?: string }) => {
    const key = new URL(url, 'http://x').searchParams.get('key')!;
    if (init?.method === 'PUT') {
      puts.push(init.body!);
      await new Promise((r) => setTimeout(r, 5));
      file.set(key, init.body!);
      return { ok: true, status: 204, text: async () => '' };
    }
    if (getFails) throw new Error('proxy not up');
    return file.has(key) ? { ok: true, status: 200, text: async () => file.get(key)! } : { ok: false, status: 404, text: async () => '' };
  }));
});

describe('fileBackedStorage(데스크탑)', () => {
  it('저장이 몰려도 파일엔 마지막 값이 남고, 밀린 중간 값은 건너뛴다', async () => {
    for (const v of ['1', '2', '3', '4']) await fileBackedStorage.setItem('rbq-settings', v);
    await vi.waitFor(() => expect(file.get('rbq-settings')).toBe('4'), 5000);
    expect(puts).toEqual(['1', '4']);
  });

  it('파일이 없으면(404) 웹뷰 저장소 값을 읽어 파일로 옮긴다', async () => {
    mem.set('rbq-theme', 'dark');
    expect(await fileBackedStorage.getItem('rbq-theme')).toBe('dark');
    await vi.waitFor(() => expect(file.get('rbq-theme')).toBe('dark'), 5000);
  });

  it('프록시가 아직이면 웹뷰 값을 쓰되 파일은 덮지 않는다', async () => {
    getFails = true; file.set('rbq-theme', 'light'); mem.set('rbq-theme', 'dark');
    expect(await fileBackedStorage.getItem('rbq-theme')).toBe('dark');
    await flush();
    expect(puts).toEqual([]);
  });

  it('파일이 정본 — 웹뷰 저장소와 다르면 파일 값', async () => {
    file.set('rbq-lang', 'en'); mem.set('rbq-lang', 'ko');
    expect(await fileBackedStorage.getItem('rbq-lang')).toBe('en');
  });
});

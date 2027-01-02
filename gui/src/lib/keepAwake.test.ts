import { beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({
  onChange: new Set<(s: string) => void>(),
  locks: [] as { released: boolean; release: () => void }[],
  grant: null as null | Promise<void>,
  held() { return this.locks.filter((l) => !l.released).length; },
  hide() { this.locks.forEach((l) => l.release()); this.onChange.forEach((f) => f('background')); },
  show() { this.onChange.forEach((f) => f('active')); },
}));
vi.stubGlobal('navigator', {
  wakeLock: {
    request: async () => {
      if (h.grant) await h.grant;
      const lock = { released: false, release() { lock.released = true; } };
      h.locks.push(lock);
      return lock;
    },
  },
});
vi.mock('react-native', () => ({
  AppState: { addEventListener: (_e: string, f: (s: string) => void) => { h.onChange.add(f); return { remove: () => h.onChange.delete(f) }; } },
}));
vi.mock('expo-modules-core', () => ({ Platform: { isDOMAvailable: true }, CodedError: Error }));
vi.mock('expo-keep-awake', async () => {
  const web = (await vi.importActual<{ default: Record<'activate' | 'deactivate', (tag: string) => Promise<void>> }>(
    '../../node_modules/expo-keep-awake/src/ExpoKeepAwake.web')).default;
  return { activateKeepAwakeAsync: () => web.activate('app'), deactivateKeepAwake: () => web.deactivate('app') };
});

import { keepAwake } from './keepAwake';

const settle = () => new Promise((r) => setTimeout(r, 0));

describe('화면 항상 켜기', () => {
  beforeEach(() => { h.locks.length = 0; h.grant = null; });

  it('창을 내렸다 올려도 다시 걸린다', async () => {
    const off = keepAwake();
    await settle();
    expect(h.held()).toBe(1);
    h.hide();
    expect(h.held()).toBe(0);
    h.show(); await settle();
    expect(h.held()).toBe(1);
    off(); await settle();
  });

  it('끄면 풀리고, 그 뒤엔 창을 내렸다 올려도 걸지 않는다', async () => {
    const off = keepAwake();
    await settle();
    off(); await settle();
    expect(h.held()).toBe(0);
    h.hide(); h.show(); await settle();
    expect(h.held()).toBe(0);
  });

  it('거는 중에 꺼지면(켤 때 기본값으로 걸다가 저장된 끔이 들어온다) 걸린 채 남지 않는다', async () => {
    let grant = () => {};
    h.grant = new Promise((r) => { grant = r; });
    const off = keepAwake();
    off();
    await settle();
    grant(); await settle();
    expect(h.held()).toBe(0);
  });
});

import { describe, it, expect, vi } from 'vitest';

const files = new Set(['RBQ-v1.2610.0.tar.gz', 'core-v1.2610.0-u24-x86_64.rbq', 'core-v1.2610.0-u24-x86_64.rbq.id',
  'core-v1.2610.0-u24-x86_64.rbq.sig', 'core-v1.2611.0-u22-x86_64.rbq.part', 'option-abc-v1.2610.0-u24-x86_64.rbo',
  'rbq-controller.apk', 'up-systemlog-2026-12-21.jsonl']);
const moved: string[] = [];
const rn = vi.hoisted(() => ({ Platform: { OS: 'android' } }));
vi.mock('react-native', () => ({ Platform: rn.Platform }));
vi.mock('expo-file-system/legacy', () => ({
  cacheDirectory: 'cache/',
  documentDirectory: 'docs/',
  readDirectoryAsync: vi.fn(async () => [...files]),
  moveAsync: async ({ from, to }: { from: string; to: string }) => { moved.push(`${from}>${to}`); },
}));

import { readDirectoryAsync } from 'expo-file-system/legacy';
import { moveOldPackages, PKG_DIR } from './pkgDir';

describe('받아 둔 패키지 폴더 (12-21)', () => {
  it('캐시가 아니라 문서 폴더', () => expect(PKG_DIR).toBe('docs/'));
  it('옛 캐시의 패키지·옵션·곁 파일만 옮기고 APK·로그는 둔다 — 한 번만', async () => {
    await Promise.all([moveOldPackages(), moveOldPackages()]);
    await moveOldPackages();
    expect(moved.sort()).toEqual([
      'cache/RBQ-v1.2610.0.tar.gz>docs/RBQ-v1.2610.0.tar.gz',
      'cache/core-v1.2610.0-u24-x86_64.rbq.id>docs/core-v1.2610.0-u24-x86_64.rbq.id',
      'cache/core-v1.2610.0-u24-x86_64.rbq.sig>docs/core-v1.2610.0-u24-x86_64.rbq.sig',
      'cache/core-v1.2610.0-u24-x86_64.rbq>docs/core-v1.2610.0-u24-x86_64.rbq',
      'cache/core-v1.2611.0-u22-x86_64.rbq.part>docs/core-v1.2611.0-u22-x86_64.rbq.part',
      'cache/option-abc-v1.2610.0-u24-x86_64.rbo>docs/option-abc-v1.2610.0-u24-x86_64.rbo',
    ].sort());
    expect(readDirectoryAsync).toHaveBeenCalledTimes(1);
  });
  it('iOS 는 캐시 그대로 — 문서 폴더는 iCloud 백업에 실리고, 다시 받을 수 있는 파일은 캐시에 두라는 게 애플 지침', async () => {
    rn.Platform.OS = 'ios';
    vi.resetModules();
    const ios = await import('./pkgDir');
    expect(ios.PKG_DIR).toBe('cache/');
    moved.length = 0;
    await ios.moveOldPackages();
    expect(moved).toEqual([]);
  });
});

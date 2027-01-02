import { beforeEach, describe, expect, it, vi } from 'vitest';
import { selectRecords, useSimProgress } from './simProgress';

const s = () => useSimProgress.getState();
const clear = (ms: number, stars: 1 | 2 | 3 = 1, hash = 'h') => ({ ms, stars, falls: 0, hash });

describe('시뮬 기록', () => {
  beforeEach(() => useSimProgress.setState({ owner: 'anon', byOwner: {} }));

  it('더 빠를 때만 최고 기록, 별은 가장 많았던 것', () => {
    expect(s().recordClear('a', clear(5000, 3))).toBe(true);
    expect(s().recordClear('a', clear(7000, 1))).toBe(false);
    expect(s().recordClear('a', clear(4000, 2))).toBe(true);
    expect(selectRecords(s()).a).toMatchObject({ bestMs: 4000, stars: 3, count: 3 });
  });

  it('판 모양이 바뀌면(hash) 옛 시간은 버리고 새로 잰다', () => {
    s().recordClear('a', clear(1000, 3, 'old'));
    expect(s().recordClear('a', clear(9000, 1, 'new'))).toBe(true);
    expect(selectRecords(s()).a).toMatchObject({ bestMs: 9000, stars: 1, hash: 'new' });
  });

  it('건너뛰기는 시간 없이 열어 두고, 나중에 깨면 덮는다', () => {
    s().skip('a');
    expect(selectRecords(s()).a).toMatchObject({ skipped: true, stars: 0 });
    expect(s().recordClear('a', clear(3000))).toBe(true);
    expect(selectRecords(s()).a.skipped).toBeUndefined();
  });

  it('깬 판은 건너뛰기로 덮지 않는다', () => {
    s().recordClear('a', clear(3000, 2));
    s().skip('a');
    expect(selectRecords(s()).a).toMatchObject({ bestMs: 3000, stars: 2 });
  });

  it('계정이 바뀌면 앞 사람 기록은 안 보인다', () => {
    s().setOwner('u1');
    s().recordClear('a', clear(3000));
    s().setOwner(null);
    expect(selectRecords(s())).toEqual({});
    s().setOwner('u2');
    expect(selectRecords(s())).toEqual({});
    s().setOwner('u1');
    expect(selectRecords(s()).a.bestMs).toBe(3000);
  });

  it('저장을 다 읽기 전에는 주인을 바꾸지 않는다 — 빈 상태가 저장을 덮지 않게', () => {
    let finish = () => {};
    const hydrated = vi.spyOn(useSimProgress.persist, 'hasHydrated').mockReturnValue(false);
    const onDone = vi.spyOn(useSimProgress.persist, 'onFinishHydration').mockImplementation((fn) => { finish = () => fn(s()); return () => {}; });
    s().setOwner('u1');
    expect(s().owner).toBe('anon');
    finish();
    expect(s().owner).toBe('u1');
    hydrated.mockRestore(); onDone.mockRestore();
  });

  it('v1 기록은 로그인 안 한 기록으로 옮긴다(초 → ms, 별 1)', () => {
    const { migrate } = useSimProgress.persist.getOptions();
    const out = migrate!({ cleared: { l01: { best: 41.25, at: '2026-09-30', count: 2 } } }, 1) as { byOwner: Record<string, unknown> };
    expect(out.byOwner.anon).toEqual({ l01: { bestMs: 41250, stars: 1, falls: 0, hash: '', at: '2026-09-30', count: 2 } });
  });

  it('v1 에서 옮긴 기록(hash 없음)은 처음 다시 깨면 새 시간으로 바뀐다', () => {
    useSimProgress.setState({ byOwner: { anon: { l01: { bestMs: 41250, stars: 1, falls: 0, hash: '', at: '', count: 1 } } } });
    expect(s().recordClear('l01', clear(50000, 2, 'x'))).toBe(true);
    expect(selectRecords(s()).l01).toMatchObject({ bestMs: 50000, stars: 2, hash: 'x', count: 2 });
  });
});

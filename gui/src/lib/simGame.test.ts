import { describe, expect, it } from 'vitest';
import { canSkip, chaseYaw, isUnlocked, levelLabel, nextTarget, openChapter, starsFor, type Records } from './simGame';

const levels = [{ id: 'a', no: 1 }, { id: 'b', no: 2 }, { id: 'c', no: 3 }, { id: 'd', no: 4 }];
const done = { bestMs: 1000, stars: 1 as const, falls: 0, hash: '', at: '', count: 1 };

describe('해금', () => {
  const open = (rec: Records, all = false) => levels.filter((l) => isUnlocked(levels, rec, l.id, all)).map((l) => l.id);

  it('처음엔 1판만', () => expect(open({})).toEqual(['a']));
  it('앞 판을 깨면 다음 판', () => expect(open({ a: done })).toEqual(['a', 'b']));
  it('건너뛴 판도 다음을 연다(별은 없다)', () => expect(open({ a: { ...done, bestMs: 0, stars: 0, skipped: true } })).toEqual(['a', 'b']));
  it('이미 깬 판은 순서가 비어도 열려 있다(옛 기록)', () => expect(open({ c: done })).toEqual(['a', 'c', 'd']));
  it('개발자 모드는 전부', () => expect(open({}, true)).toEqual(['a', 'b', 'c', 'd']));
  it('없는 판은 닫혀 있다', () => expect(isUnlocked(levels, {}, 'zz', false)).toBe(false));
});

describe('별', () => {
  it('깨면 1개', () => expect(starsFor(60_001, 40_000, 0)).toBe(1));
  it('1.5×par 까지 2개', () => expect(starsFor(60_000, 40_000, 3)).toBe(2));
  it('1.15×par 까지이고 무낙하면 3개', () => expect(starsFor(46_000, 40_000, 0)).toBe(3));
  it('빨라도 떨어졌으면 2개', () => expect(starsFor(30_000, 40_000, 1)).toBe(2));
  it('기준 시간이 없으면 1개', () => expect(starsFor(10, 0, 0)).toBe(1));
});

describe('진행 알약', () => {
  it('지금 노릴 수 있는 별과 그 시간 — 알약의 목표는 starsFor 와 같은 경계다', () => {
    expect(nextTarget(0, 40_000, 0)).toEqual({ stars: 3, ms: 46_000 });
    expect(nextTarget(46_000, 40_000, 0)).toEqual({ stars: 3, ms: 46_000 });
    expect(nextTarget(46_001, 40_000, 0)).toEqual({ stars: 2, ms: 60_000 });
    expect(nextTarget(0, 40_000, 1)).toEqual({ stars: 2, ms: 60_000 });
    expect(nextTarget(60_001, 40_000, 0)).toBeNull();
    expect(nextTarget(0, 0, 0)).toBeNull();
  });

  it('판 번호는 장-판', () => {
    expect([levelLabel({ no: 1, chapter: 1 }), levelLabel({ no: 10, chapter: 1 }), levelLabel({ no: 32, chapter: 4 }), levelLabel({ no: 100, chapter: 10 })])
      .toEqual(['1-1', '1-10', '4-2', '10-10']);
  });
});

describe('레벨 지도', () => {
  const two = [{ id: 'a', no: 1, chapter: 1 }, { id: 'b', no: 2, chapter: 1 }, { id: 'c', no: 3, chapter: 2 }, { id: 'd', no: 4, chapter: 3 }];
  it('지금 판이 아직 안 깬 판이면 그 장', () => expect(openChapter(two, { a: done }, 'c')).toBe(2));
  it('지금 판을 이미 깼으면(앱을 다시 켠 직후의 1판 포함) 이어서 할 장', () => expect(openChapter(two, { a: done, b: done }, 'a')).toBe(2));
  it('건너뛴 판은 지나간 판', () => expect(openChapter(two, { a: done, b: { ...done, skipped: true }, c: done }, 'a')).toBe(3));
  it('다 깼으면 마지막 장', () => expect(openChapter(two, { a: done, b: done, c: done, d: done }, 'a')).toBe(3));
  it('모르는 판이면 이어서 할 장', () => expect(openChapter(two, {}, 'zz')).toBe(1));
});

describe('따라가기 시점', () => {
  it('목표 각으로 부드럽게 — ±π 를 넘을 때 반대로 돌지 않는다', () => {
    const a = chaseYaw(3.0, -3.0, 1 / 60);
    expect(a).toBeGreaterThan(3.0);
    expect(a).toBeLessThan(3.1);
    expect(chaseYaw(1, 1, 1 / 60)).toBeCloseTo(1);
    expect(chaseYaw(0, 1, 10)).toBeCloseTo(1);
  });
});

describe('건너뛰기', () => {
  it('낙하 10번 또는 다시 3번', () => {
    expect(canSkip({ falls: 9, restarts: 2 })).toBe(false);
    expect(canSkip({ falls: 10, restarts: 0 })).toBe(true);
    expect(canSkip({ falls: 0, restarts: 3 })).toBe(true);
  });
});

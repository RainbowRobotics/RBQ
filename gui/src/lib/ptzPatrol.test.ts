import { describe, expect, it } from 'vitest';
import { patrolArrived, patrolStart, patrolStep, PATROL_TIMEOUT_MS } from './ptzPatrol';

const deg = (d: number) => (d * Math.PI) / 180;
const A = { name: '1', pan: 0, tilt: 0, zoom: 1 };
const B = { name: '2', pan: deg(40), tilt: deg(-10), zoom: 8 };
const C = { name: '3', pan: deg(-30), tilt: 0, zoom: 3 };

describe('ptzPatrol', () => {
  it('도착: 팬·틸트 1° 안, 줌 5 % 안 — 위치를 모르면 아님', () => {
    expect(patrolArrived(B, { pan: deg(40.8), tilt: deg(-10.5), zoom: 8.3 })).toBe(true);
    expect(patrolArrived(B, { pan: deg(41.5), tilt: deg(-10), zoom: 8 })).toBe(false);
    expect(patrolArrived(B, { pan: deg(40), tilt: deg(-10), zoom: 8.6 })).toBe(false);
    expect(patrolArrived(B, { pan: deg(40), tilt: null, zoom: 8 })).toBe(false);
    expect(patrolArrived(B, null)).toBe(false);
  });

  it('이동 → 도착하면 머묾, 머문 시간이 지나면 다음으로 goTo', () => {
    let run = patrolStart(0);
    let r = patrolStep(run, [A, B, C], { pan: deg(20), tilt: 0, zoom: 1 }, 500, 10);
    expect(r).toEqual({ run, go: false });
    r = patrolStep(run, [A, B, C], { pan: 0, tilt: 0, zoom: 1 }, 1500, 10)!;
    expect(r.run).toEqual({ i: 0, phase: 'dwell', since: 1500 });
    expect(r.go).toBe(false);
    run = r.run;
    expect(patrolStep(run, [A, B, C], null, 11000, 10)!.go).toBe(false);
    r = patrolStep(run, [A, B, C], null, 11500, 10)!;
    expect(r).toEqual({ run: { i: 1, phase: 'move', since: 11500 }, go: true });
  });

  it('도착을 못 봐도 시간 초과면 머묾으로', () => {
    const run = { i: 1, phase: 'move' as const, since: 0 };
    expect(patrolStep(run, [A, B], null, PATROL_TIMEOUT_MS - 1, 5)!.run.phase).toBe('move');
    expect(patrolStep(run, [A, B], null, PATROL_TIMEOUT_MS, 5)!.run.phase).toBe('dwell');
  });

  it('끝이면 맨 앞 프리셋으로 — 끝없이 돈다', () => {
    const r = patrolStep({ i: 2, phase: 'dwell', since: 0 }, [A, B, C], null, 5000, 5)!;
    expect(r).toEqual({ run: { i: 0, phase: 'move', since: 5000 }, go: true });
  });

  it('프리셋이 2 개 밑이면 멈춤, 지워서 번호가 넘치면 처음부터', () => {
    expect(patrolStep(patrolStart(0), [A], null, 0, 10)).toBeNull();
    expect(patrolStep(patrolStart(0), [], null, 0, 10)).toBeNull();
    expect(patrolStep({ i: 2, phase: 'move', since: 0 }, [A, B], null, 100, 10)).toEqual({ run: patrolStart(100), go: true });
  });
});

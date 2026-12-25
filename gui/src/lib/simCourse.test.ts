import { describe, it, expect } from 'vitest';
import { FALL_HOLD_MS, levelHash, levelLength, LEVELS, stepCourse, respawnPoint, killZ, fmtTime, groundAt, footprintGround, gateShown, STUCK_MS, type Level, type Progress } from './simCourse';

const L: Level = {
  id: 't', no: 1, chapter: 1, name: '시험',
  spawn: { x: 0, y: 0, z: 0, yaw: 0 },
  gates: [{ x: 3, y: 0, z: 0 }, { x: 6, y: 0, z: 0.5, facing: 90, tol: 30 }],
  goal: { x: 9, y: 0, z: 0.5, hx: 0.8, hy: 0.8 },
  boxes: [{ x: 4, y: 0, z: -0.15, hx: 6, hy: 1, hz: 0.15, m: 'c' }],
};
const P0: Progress = { passed: 0, done: false };
const at = (x: number, y: number, z: number, yawDeg = 0) => ({ x, y, z, yaw: (yawDeg * Math.PI) / 180 });

describe('시뮬 코스 판정', () => {
  it('게이트를 건너뛰고 결승에 가도 클리어가 아니다(지름길 차단)', () => {
    const r = stepCourse(L, P0, at(9, 0, 1.0));
    expect(r.ev).toBeNull();
    expect(r.prog.done).toBe(false);
  });

  it('게이트는 순서대로만 — 2번 자리에 먼저 서도 1번이 안 되어 있으면 무시', () => {
    expect(stepCourse(L, P0, at(6, 0, 1.0, 90)).ev).toBeNull();
    const r = stepCourse(L, P0, at(3.2, 0.3, 0.5));
    expect(r.ev).toEqual({ t: 'gate', n: 1, total: 2 });
  });

  it('게이트 높이가 다르면(아래층·공중) 통과가 아니다', () => {
    expect(stepCourse(L, P0, at(3, 0, 2.5)).ev).toBeNull();
    expect(stepCourse(L, P0, at(3, 0, 0.05)).ev).toBeNull();
  });

  it('옆걸음 게이트는 정면이 요구 방향일 때만 통과 — 돌아서 걸어가면 인정 안 됨', () => {
    const p1: Progress = { passed: 1, done: false };
    expect(stepCourse(L, p1, at(6, 0, 1.0, 0)).ev).toEqual({ t: 'wrongFacing', n: 2 });
    expect(stepCourse(L, p1, at(6, 0, 1.0, 110)).ev).toEqual({ t: 'gate', n: 2, total: 2 });
    expect(stepCourse(L, p1, at(6, 0, 1.0, -270)).ev?.t).toBe('gate');
  });

  it('방향 게이트 둘 사이(옆·뒤 구간)에서 몸을 돌리면 그 구간 첫 게이트부터 다시', () => {
    const two: Level = { ...L, gates: [{ x: 3, y: 0, z: 0, facing: 90 }, { x: 6, y: 0, z: 0, facing: 90 }] };
    const p1: Progress = { passed: 1, done: false };
    expect(stepCourse(two, p1, at(4.5, 0, 0.5, 90)).ev).toBeNull();
    const r = stepCourse(two, p1, at(4.5, 0, 0.5, 0));
    expect(r.ev).toEqual({ t: 'wrongFacing', n: 1 });
    expect(r.prog.passed).toBe(0);
    const turn: Level = { ...L, gates: [{ x: 3, y: 0, z: 0, facing: 0 }, { x: 6, y: 0, z: 0, facing: 90 }] };
    expect(stepCourse(turn, p1, at(4.5, 0, 0.5, 45)).ev).toBeNull();
  });

  it('게이트를 다 지난 뒤 결승 발판 위에 서면 클리어, 그 뒤로는 이벤트 없음', () => {
    const p2: Progress = { passed: 2, done: false };
    const r = stepCourse(L, p2, at(9.3, 0.2, 1.0));
    expect(r.ev).toEqual({ t: 'clear' });
    expect(r.prog.done).toBe(true);
    expect(stepCourse(L, r.prog, at(9.3, 0.2, -5)).ev).toBeNull();
  });

  it('떨어지면 마지막 통과 게이트로, 방향은 다음 목표를 향해', () => {
    expect(killZ(L)).toBeCloseTo(-1.2);
    const r = stepCourse(L, { passed: 1, done: false }, at(4, 3, -2));
    expect(r.ev?.t).toBe('fall');
    expect(r.ev && r.ev.t === 'fall' && r.ev.to).toEqual({ x: 3, y: 0, z: 0, yaw: 0 });
    expect(respawnPoint(L, 0)).toEqual(L.spawn);
    expect(respawnPoint(L, 2).yaw).toBe(90);
  });

  it('복귀 직후 큐에 남은 낙하 pose 는 다시 세지 않는다', () => {
    const r1 = stepCourse(L, { passed: 1, done: false }, at(4, 3, -2), 1000);
    expect(r1.ev?.t).toBe('fall');
    expect(stepCourse(L, r1.prog, at(4, 3, -2.1), 1100).ev).toBeNull();
    expect(stepCourse(L, r1.prog, at(4, 3, -2), 1000 + FALL_HOLD_MS + 1).ev?.t).toBe('fall');
  });

  it('맞닿은 발판의 이음매는 허공이 아니다(부동소수점 오차)', () => {
    const lv: Level = { ...L, boxes: [
      { x: 2.3, y: 0, z: 0.55, hx: 0.6, hy: 0.7, hz: 0.15, m: 'c' },
      { x: 4.9, y: 0, z: 0.55, hx: 2, hy: 0.3, hz: 0.15, m: 'c' },
    ] };
    expect(groundAt(lv, 2.9, 0)).toBe(0.55 + 0.15);
  });

  it('판 지문 — 모양이 바뀌면 달라지고 이름·설명이 바뀌어도 같다', () => {
    expect(levelHash({ ...L, name: '다른 이름', teach: '설명' })).toBe(levelHash(L));
    expect(levelHash({ ...L, goal: { ...L.goal, x: 9.1 } })).not.toBe(levelHash(L));
    expect(levelHash(L)).toMatch(/^[0-9a-f]{8}$/);
  });

  it('판 길이 — 시작점·게이트·결승을 잇는 선', () => {
    expect(levelLength(L)).toBeCloseTo(9, 5);
  });

  it('지면 높이 — 평판·경사판(피치·롤)·yaw 상자, 허공은 null', () => {
    const lv: Level = { ...L, boxes: [
      { x: 0, y: 0, z: -0.15, hx: 1, hy: 1, hz: 0.15, m: 'c' },
      { x: 5, y: 0, z: 0.5 - 0.1 / Math.cos(10 * Math.PI / 180), hx: 1, hy: 1, hz: 0.1, m: 'c', pitch: -10 },
      { x: 0, y: 5, z: 0.4, hx: 1, hy: 1, hz: 0.1, m: 'c', roll: 8 },
      { x: 10, y: 0, z: 0.25, hx: 1, hy: 0.2, hz: 0.25, m: 'c', yaw: 90 },
    ] };
    expect(groundAt(lv, 0.5, 0.5)).toBeCloseTo(0);
    expect(groundAt(lv, 5, 0)).toBeCloseTo(0.5, 2);
    expect(groundAt(lv, 5.5, 0)!).toBeGreaterThan(groundAt(lv, 4.5, 0)!);
    expect(groundAt(lv, 0, 5.5)!).toBeGreaterThan(groundAt(lv, 0, 4.5)!);
    expect(groundAt(lv, 10, 0.8)).toBeCloseTo(0.5);
    expect(groundAt(lv, 20, 20)).toBeNull();
    const st: Level = { ...L, gates: [{ x: 0, y: 0, z: 0 }], boxes: [
      { x: 0, y: 0, z: 0, hx: 0.16, hy: 1, hz: 0.3, m: 's' }, { x: 0.32, y: 0, z: 0.07, hx: 0.16, hy: 1, hz: 0.37, m: 's' }] };
    expect(footprintGround(st, 0, 0, 0)).toBeCloseTo(0.44);
    expect(respawnPoint(st, 1).z).toBeCloseTo(0.44);
  });

  it('보행 중 틈에 걸쳐 몸이 낮게 3초 넘게 끼면 마지막 게이트로 복귀 — 앉기(보행 아님)·평지는 제외', () => {
    const G: Level = { ...L, boxes: [{ x: 1, y: 0, z: -0.15, hx: 2.9, hy: 1, hz: 0.15, m: 'c' }, { x: 7.1, y: 0, z: -0.15, hx: 3, hy: 1, hz: 0.15, m: 'c' }] };
    let p: Progress = { passed: 1, done: false };
    const low = at(4, 0, 0.25);
    p = stepCourse(G, p, low, 1000, true).prog;
    expect(stepCourse(G, p, low, 1000 + STUCK_MS - 10, true).ev).toBeNull();
    const r = stepCourse(G, p, low, 1000 + STUCK_MS + 10, true);
    expect(r.ev?.t).toBe('fall');
    expect(r.ev && r.ev.t === 'fall' && r.ev.stuck).toBe(true);
    let q: Progress = { passed: 1, done: false };
    q = stepCourse(G, q, low, 1000, false).prog;
    expect(stepCourse(G, q, low, 9000, false).ev).toBeNull();
    let w: Progress = stepCourse(G, { passed: 1, done: false }, low, 1, true).prog;
    w = stepCourse(G, w, at(4, 0, 0.5), 1500, true).prog;
    expect(stepCourse(G, w, low, 2000, true).ev).toBeNull();
    let f: Progress = { passed: 1, done: false };
    for (let t = 1; t < STUCK_MS * 2; t += 500) { const r2 = stepCourse(G, f, at(1, 0, 0.25), t, true); f = r2.prog; expect(r2.ev).toBeNull(); }
  });

  it('계단을 내려가는 중(몸 아래 지면 기준 정상 높이)은 끼임이 아니다 · 낮아도 나아가면 아니다', () => {
    const st: Level = { ...L, gates: [{ x: 5, y: 0, z: 0 }], boxes: [
      { x: 0, y: 0, z: 0.2, hx: 0.16, hy: 1, hz: 0.5, m: 's' }, { x: 0.32, y: 0, z: 0.13, hx: 0.16, hy: 1, hz: 0.43, m: 's' }] };
    let p: Progress = { passed: 0, done: false };
    for (let t = 0; t <= STUCK_MS + 500; t += 250) {
      const r = stepCourse(st, p, at(0.32, 0, 1.01), 1 + t, true); p = r.prog;
      expect(r.ev).toBeNull();
    }
    const G2: Level = { ...L, boxes: [{ x: 1, y: 0, z: -0.15, hx: 2.9, hy: 1, hz: 0.15, m: 'c' }, { x: 7.1, y: 0, z: -0.15, hx: 3, hy: 1, hz: 0.15, m: 'c' }] };
    let q: Progress = { passed: 1, done: false };
    for (let t = 0, x = 3.7; t <= STUCK_MS * 2; t += 500, x += 0.4) {
      const r = stepCourse(G2, q, at(x, 0, 0.25), 1 + t, true); q = r.prog;
      expect(r.ev?.t === 'fall').toBe(false);
    }
  });

  it('기록 표기', () => {
    expect(fmtTime(83.44)).toBe('1:23.4');
    expect(fmtTime(5)).toBe('0:05.0');
    expect(fmtTime(9.96)).toBe('0:10.0');
    expect(fmtTime(59.96)).toBe('1:00.0');
  });

  it('게이트는 다음 3개만 그린다 — 지난 것과 먼 것은 숨긴다', () => {
    expect([0, 1, 2, 3, 4, 5, 6].filter((i) => gateShown(i, 2))).toEqual([2, 3, 4]);
  });

  it('장식(deco)은 화면에만 있다 — 지면도 아니고, 낙하 기준도 안 내리고, 기록 지문에도 안 든다', () => {
    const D: Level = { ...L, boxes: [...L.boxes, { x: 20, y: 0, z: -3, hx: 2, hy: 2, hz: 0.1, m: 'c', deco: 1 }] };
    expect(groundAt(D, 20, 0)).toBeNull();
    expect(killZ(D)).toBe(killZ(L));
    expect(levelHash(D)).toBe(levelHash(L));
  });
});

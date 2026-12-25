import { describe, expect, it } from 'vitest';
import type { Level } from '@/lib/simCourse';
import { autoStart, autoStep } from './autopilot';

const level = (gates: Level['gates']): Level => ({
  id: 't', no: 1, chapter: 1, name: 't', spawn: { x: 0, y: 0, z: 0, yaw: 0 }, gates,
  goal: { x: 9, y: 9, z: 0, hx: 0.6, hy: 0.6 }, boxes: [],
});
const pose = (x: number, y: number, yawDeg = 0) => ({ x, y, z: 0.5, yaw: (yawDeg * Math.PI) / 180 });

describe('자동조종', () => {
  it('목표가 정면이면 곧장 전속', () => {
    const l = level([{ x: 4, y: 0, z: 0 }]);
    const r = autoStep(l, autoStart(l), 0, null, pose(0, 0));
    expect(r.vx).toBeGreaterThan(0.9);
    expect(Math.abs(r.wz)).toBeLessThan(0.05);
  });

  it('목표가 왼쪽이면 왼쪽(+wz)으로 돌고 거의 나아가지 않는다', () => {
    const l = level([{ x: 0, y: 4, z: 0 }]);
    const r = autoStep(l, autoStart(l), 0, null, pose(0, 0));
    expect(r.wz).toBeGreaterThan(0.9);
    expect(r.vx).toBeLessThan(0.1);
  });

  it('옆걸음 게이트는 방향을 지키고 옆으로 간다', () => {
    const l = level([{ x: 0, y: 3, z: 0, facing: 0 }]);
    const r = autoStep(l, autoStart(l), 0, null, pose(0, 0));
    expect(r.vy).toBeGreaterThan(0.9);
    expect(Math.abs(r.vx)).toBeLessThan(0.05);
    expect(Math.abs(r.wz)).toBeLessThan(0.05);
  });

  it('크게 돌아야 하는 방향 게이트는 자리까지 간 뒤 제자리에서 돌고 나서 뒤로 간다', () => {
    const l = level([{ x: 2, y: 0, z: 0, facing: 180 }, { x: 4, y: 0, z: 0, facing: 180 }]);
    let r = autoStep(l, autoStart(l), 0, null, pose(0, 0));
    expect(r.vx).toBeGreaterThan(0.3);
    expect(r.vy).toBe(0);
    expect(Math.abs(r.wz)).toBeLessThan(0.05);
    r = autoStep(l, r.st, 0, null, pose(1.9, 0));
    expect([r.vx, r.vy]).toEqual([0, 0]);
    expect(Math.abs(r.wz)).toBeGreaterThan(0.5);
    r = autoStep(l, r.st, 1, null, pose(2, 0, 180));
    expect(r.vx).toBeLessThan(-0.5);
  });

  it('방향을 지키며 옮길 때도 목표 쪽으로 곧게 간다 — 속도는 비율대로 줄인다', () => {
    const l = level([{ x: 3, y: -1, z: 0, facing: 0 }]);
    const r = autoStep(l, autoStart(l), 0, null, pose(0, 0));
    expect(r.vy / r.vx).toBeCloseTo(-1 / 3, 2);
    expect(r.vx).toBeLessThanOrEqual(0.6);
  });

  it('돌아야 하는 자리가 등 뒤면 몸을 돌리지 않고 물러서서 간다', () => {
    const l = level([{ x: 1, y: 0, z: 0, facing: 180 }]);
    const r = autoStep(l, autoStart(l), 0, null, pose(1.5, 0));
    expect(r.vx).toBeLessThan(-0.2);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
  });

  it('붙들 모서리가 등 뒤여도 돌아서지 않고 물러선다', () => {
    const l = level([{ x: 3, y: 0, z: 0 }, { x: 3, y: 3, z: 0 }]);
    const r = autoStep(l, autoStart(l), 1, { t: 'gate', n: 1, total: 2 }, pose(2.5, 0, 180));
    expect(r.vx).toBeLessThan(-0.2);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
  });

  it('중심까지 조금 남아도 로봇이 실제로 움직일 만큼의 속도를 낸다', () => {
    const l = level([{ x: 2, y: 0, z: 0, facing: 0 }, { x: 2, y: 2, z: 0, facing: 0 }]);
    const r = autoStep(l, autoStart(l), 1, { t: 'gate', n: 1, total: 2 }, pose(2, -0.3));
    expect(r.vy).toBeGreaterThanOrEqual(0.45);
    expect(Math.abs(r.vx)).toBeLessThan(0.1);
  });

  it('옆걸음이 끝나는 게이트는 중심까지 마저 옆으로 간 뒤에 나아간다', () => {
    const l = level([{ x: 2, y: 0, z: 0, facing: 0 }, { x: 2, y: 2, z: 0, facing: 0 }, { x: 3, y: 2.35, z: 0 }]);
    const r = autoStep(l, autoStart(l), 2, { t: 'gate', n: 2, total: 3 }, pose(2, 1.4));
    expect(r.vy).toBeGreaterThan(0.4);
    expect(Math.abs(r.vx)).toBeLessThan(0.1);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
  });

  it('옆으로 자리를 맞출 때는 좁은 길에 들어갈 만큼 바짝 붙는다', () => {
    const l = level([{ x: 2, y: 0, z: 0, facing: 0 }, { x: 2, y: 2, z: 0, facing: 0 }, { x: 4, y: 2, z: 0 }]);
    const first = autoStep(l, autoStart(l), 2, { t: 'gate', n: 2, total: 3 }, pose(2, 1.4));
    const r = autoStep(l, first.st, 2, null, pose(2, 1.8));
    expect(r.vy).toBeGreaterThanOrEqual(0.45);
  });

  it('옆걸음 시작 게이트는 중심까지 간 뒤 옆으로 간다', () => {
    const l = level([{ x: 2, y: 0, z: 0, facing: 0 }, { x: 2, y: 2, z: 0, facing: 0 }]);
    let r = autoStep(l, autoStart(l), 1, { t: 'gate', n: 1, total: 2 }, pose(1.4, 0));
    expect(r.vx).toBeGreaterThan(0.1);
    expect(Math.abs(r.vy)).toBeLessThan(0.1);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
    r = autoStep(l, r.st, 1, null, pose(1.9, 0));
    expect(r.vy).toBeGreaterThan(0.5);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
  });

  it('모퉁이를 돌아 방향 게이트로 갈 때도 중심에서 돌고 나간다', () => {
    const l = level([{ x: 2, y: 0, z: 0 }, { x: 2, y: 2, z: 0, facing: 90 }]);
    let r = autoStep(l, autoStart(l), 1, { t: 'gate', n: 1, total: 2 }, pose(1.4, 0));
    expect(r.vx).toBeGreaterThan(0.1);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
    r = autoStep(l, r.st, 1, null, pose(1.9, 0));
    expect(r.vx).toBe(0);
    expect(r.wz).toBeGreaterThan(0.5);
  });

  it('크게 꺾이는 게이트는 중심까지 간 뒤 제자리에서 돌고 다시 나간다', () => {
    const l = level([{ x: 3, y: 0, z: 0 }, { x: 3, y: 3, z: 0 }]);
    let r = autoStep(l, autoStart(l), 1, { t: 'gate', n: 1, total: 2 }, pose(2.2, 0));
    expect(r.vx).toBeGreaterThan(0.1);
    expect(r.vx).toBeLessThanOrEqual(0.5);
    expect(Math.abs(r.wz)).toBeLessThan(0.1);
    r = autoStep(l, r.st, 1, null, pose(2.9, 0));
    expect(r.vx).toBe(0);
    expect(r.wz).toBeGreaterThan(0.5);
    r = autoStep(l, r.st, 1, null, pose(2.9, 0, 90));
    r = autoStep(l, r.st, 1, null, pose(2.9, 0.1, 90));
    expect(r.vx).toBeGreaterThan(0.9);
  });

  it('복귀하면 붙들던 모서리를 버리고 마지막 게이트를 기준선 시작으로 잡는다', () => {
    const l = level([{ x: 3, y: 0, z: 0 }, { x: 3, y: 3, z: 0 }]);
    const turning = autoStep(l, autoStart(l), 1, { t: 'gate', n: 1, total: 2 }, pose(2.2, 0));
    const r = autoStep(l, turning.st, 1, { t: 'fall', to: { x: 3, y: 0, z: 0, yaw: 90 } }, pose(3, 0, 90));
    expect(r.st.hold).toBeNull();
    expect(r.st.pivot).toBe(false);
    expect(r.st.prev).toEqual({ x: 3, y: 0 });
    expect([r.vx, r.vy, r.wz]).toEqual([0, 0, 0]);
  });
});

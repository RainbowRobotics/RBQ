import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { antennaNeck, antennaDir, ANT_LEN, GUARD_ENV, type V3 } from './payloadAntenna';
import { STACK_X } from './mountTf';

const v = (p: V3) => new THREE.Vector3(...p);
function hitsGuard([x, y, z]: V3, r: number) {
  const G = GUARD_ENV;
  const arch = G.arches.some(([a, b]) => x > a - r && x < b + r) && Math.abs(y) < G.half + r && z > G.floor - r && z < G.top + r;
  const slab = x > G.arches[0][1] - r && x < G.arches[1][0] + r && Math.abs(y) < G.half + r && z > G.slabZ - r && z < G.top + r;
  return arch || slab;
}
describe('antennaNeck — 맨 아래 함의 안테나가 가드 다리 바깥으로', () => {
  it('목(코일 반지름 2.4 mm)과 고무 안테나(반지름 7.5 mm)가 가드와 안 겹친다', () => {
    const z0 = 0.069;
    const toRobot = ([f, s, up]: V3, side: number): V3 => [STACK_X + f, side * s, z0 + up];
    for (const side of [-1, 1]) {
      const [p0, p1, p2, p3] = antennaNeck().map(v);
      const neck = new THREE.CubicBezierCurve3(p0, p1, p2, p3);
      for (const p of neck.getSpacedPoints(100)) expect(hitsGuard(toRobot([p.x, p.y, p.z], side), 0.0024)).toBe(false);
      const d = antennaDir();
      for (let t = 0; t <= ANT_LEN; t += 0.002) {
        const e = antennaNeck()[3];
        expect(hitsGuard(toRobot([e[0] + d[0] * t, e[1] + d[1] * t, e[2] + d[2] * t], side), 0.0075)).toBe(false);
      }
    }
  });
  it('목 끝 방향 = 안테나 방향(꺾이지 않는다)', () => {
    const [p0, p1, p2, p3] = antennaNeck().map(v);
    const tan = new THREE.CubicBezierCurve3(p0, p1, p2, p3).getTangent(1);
    expect(tan.angleTo(v(antennaDir()))).toBeLessThan(0.01);
  });
});

import { describe, it, expect } from 'vitest';
import { parseFrontFootRef, SIZEOF } from './robotState';

function frame(active: number, ref: [number, number, number], lead = 0): ArrayBuffer {
  const buf = new ArrayBuffer(lead + SIZEOF.FRONT_FOOT_REF);
  const dv = new DataView(buf, lead);
  dv.setUint8(0, active);
  ref.forEach((v, i) => dv.setFloat32(4 + i * 4, v, true));
  return buf;
}

describe('parseFrontFootRef', () => {
  it('active 와 몸통 프레임 좌표를 읽는다(앞 3B 태그 뒤 오프셋 포함)', () => {
    const r = parseFrontFootRef(frame(1, [0.5, -0.125, -0.25], 3), 3);
    expect(r.active).toBe(true);
    expect(r.refB).toEqual([0.5, -0.125, -0.25]);
  });
  it('active 0 이면 false', () => {
    expect(parseFrontFootRef(frame(0, [1, 2, 3])).active).toBe(false);
  });
});

it('reads joint mode independently of the hidden QP marker, retaining the 16-byte layout', () => {
  const buf = frame(0, [1, 2, 3]);
  new DataView(buf).setUint8(1, 4);
  expect(parseFrontFootRef(buf)).toEqual({ active: false, controlMode: 4, refB: [1, 2, 3] });
  expect(SIZEOF.FRONT_FOOT_REF).toBe(16);
  expect(parseFrontFootRef(frame(1, [0, 0, 0])).controlMode).toBe(0);
});

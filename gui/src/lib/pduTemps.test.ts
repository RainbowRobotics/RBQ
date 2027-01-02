import { describe, expect, it } from 'vitest';
import { normalizePduFd } from '@/lib/pduFd';
import { pduTemps } from '@/lib/pduTemps';

const pdu = { tempPdu: 30, tempPs: 31, batSwL: true, batSwR: true };
const fd = normalizePduFd({ pdu_fd: { temperature: [28.4, 29, 41, 44, 39].map((value, index) => ({ index, name: '', value })) } });

describe('pduTemps', () => {
  it('FD — 다섯 곳을 로봇 순서대로', () => {
    expect(pduTemps(pdu, true, fd).map((x) => x.value)).toEqual([28.4, 29, 41, 44, 39]);
  });
  it('FD — REST 가 없으면 프레임의 배터리 둘만', () => {
    expect(pduTemps(pdu, true, null).map((x) => x.value)).toEqual([30, 31, null, null, null]);
  });
  it('FD — 빠진 배터리는 값 없음', () => {
    expect(pduTemps({ ...pdu, batSwR: false }, true, fd)[1].value).toBeNull();
  });
  it('클래식 — PDU·PS 두 곳', () => {
    expect(pduTemps(pdu, false, null).map((x) => [x.nm, x.value])).toEqual([['PDU', 30], ['PS', 31]]);
  });
});

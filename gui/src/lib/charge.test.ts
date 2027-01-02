import { describe, it, expect } from 'vitest';
import { chargeMinutes, chargeView, packInAmps, packViews, robotCharging } from './charge';
import type { PduState } from './robotState';

const rail = (v: number, a: number) => ({ v, a });
const pdu = (o: { l?: number; r?: number; swL?: boolean; swR?: boolean; chg?: number } = {}): PduState => ({
  batSwL: o.swL ?? true, batSwR: o.swR ?? true, chgE: false, chgS: true,
  rails: { total: rail(54, 2), batL: rail(54, o.l ?? 0), batR: rail(54, o.r ?? 0), leg: rail(0, 0), add: rail(0, 0), ext: rail(0, 0), chg: rail(58, o.chg ?? 0) },
} as unknown as PduState);
const avg = (a: number) => ({ a, t: 0 });

describe('packInAmps', () => {
  it('두 팩의 충전 전류 합(+ = 충전). BMS 는 + = 방전이라 부호를 뒤집는다', () => { expect(packInAmps(pdu({ l: -6.7, r: -6.8 }))).toBeCloseTo(13.5); });
  it('인식 안 된 팩과 값 없음(327.67)은 뺀다', () => {
    expect(packInAmps(pdu({ l: -9, r: -9, swL: false }))).toBeCloseTo(9);
    expect(packInAmps(pdu({ l: 327.67, r: -8.9 }))).toBeCloseTo(8.9);
  });
});

describe('robotCharging', () => {
  it('FD 는 팩 전류 — 레일이 0 이어도(Bomi 43/54) 팩이 받으면 충전 중', () => { expect(robotCharging(true, avg(8.9), avg(0))).toBe(true); });
  it('FD 완충 뒤 레일 1.4~2.2 A 가 흘러도 팩 0 이면 충전 아님', () => { expect(robotCharging(true, avg(0.1), avg(2.2))).toBe(false); });
  it('클래식은 종전대로 충전 레일 > 1 A', () => { expect(robotCharging(false, null, avg(1.8))).toBe(true); });
  it('클래식 대기 0.45 A 는 충전 아님', () => { expect(robotCharging(false, null, avg(0.45))).toBe(false); });
  it('클래식 S1(12-03): 안 꽂았는데 레일 30.8 A(영점 이상)는 충전 아님, 꽂으면(chgE) 충전 중', () => {
    expect(robotCharging(false, null, avg(30.8), false)).toBe(false);
    expect(robotCharging(false, null, avg(46.5), true)).toBe(true);
  });
  it('클래식 비트가 안 서는 기체(09-01): 레일 5.43 A 면 충전 중', () => { expect(robotCharging(false, null, avg(5.43), false)).toBe(true); });
  it('FD 는 연결 비트로 충전이라 하지 않는다(팩 전류만)', () => { expect(robotCharging(true, avg(0.1), avg(0), true)).toBe(false); });
});

describe('chargeMinutes — 실측 구간', () => {
  it('Bomi 10-06 대기 충전 8→39%, 팩 13.5 A, 실제 24분', () => { expect(chargeMinutes(8, 39, 2, 13.5)).toBe(25); });
});

describe('chargeView', () => {
  const now = 100_000;
  it('FD 80% 미만 충전 중 — 80%까지 분, 그 뒤는 꼬리 안내', () => {
    const v = chargeView({ fd: true, pdu: pdu({ l: -4.45, r: -4.45 }), pct: 38, packAvg: avg(8.9), now });
    expect(v.to80Min).toBe(51);
    expect(v.tail).toBe(true);
    expect(v.issues).toEqual([]);
  });
  it('80% 넘으면 숫자를 내지 않는다(꼬리만)', () => {
    const v = chargeView({ fd: true, pdu: pdu({ l: -2, r: -2 }), pct: 86, packAvg: avg(4), now });
    expect(v.to80Min).toBeNull();
    expect(v.tail).toBe(true);
  });
  it('팩 하나로 충전 — 용량이 절반이라 시간도 절반 용량으로', () => {
    const v = chargeView({ fd: true, pdu: pdu({ r: -8.9, swL: false }), pct: 38, packAvg: avg(8.9), now });
    expect(v.issues).toEqual(['one-pack']);
    expect(v.to80Min).toBe(25);
  });
  it('단자 연결 20초가 지나도 전류가 없으면 경고, 그 전·완충 직전은 아니다', () => {
    const base = { fd: true, pdu: pdu(), packAvg: avg(0.05) };
    expect(chargeView({ ...base, pct: 68, plugSince: now - 25_000, now }).issues).toEqual(['no-current']);
    expect(chargeView({ ...base, pct: 68, plugSince: now - 10_000, now }).issues).toEqual([]);
    expect(chargeView({ ...base, pct: 97, plugSince: now - 60_000, now }).issues).toEqual([]);
  });
  it('잔량을 아직 모르면(null) 0 % 로 셈하지 않는다 — 시간·꼬리·전류 없음 경고를 내지 않는다', () => {
    const v = chargeView({ fd: true, pdu: pdu({ l: -4.45, r: -4.45 }), pct: null, packAvg: avg(8.9), now });
    expect(v).toEqual({ charging: true, amps: 8.9, to80Min: null, tail: false, issues: [] });
    expect(chargeView({ fd: true, pdu: pdu(), pct: null, packAvg: avg(0.05), plugSince: now - 25_000, now }).issues).toEqual([]);
  });
  it('클래식 S1: 연결(plugSince)이 있으면 레일이 이상해도 충전 중, 없으면 아님', () => {
    expect(chargeView({ fd: false, pdu: pdu(), pct: 58, railAvg: avg(46.5), plugSince: now - 5_000, now }).charging).toBe(true);
    expect(chargeView({ fd: false, pdu: pdu(), pct: 46, railAvg: avg(30.8), plugSince: null, now }).charging).toBe(false);
  });
  it('클래식은 시간·예외를 내지 않는다', () => {
    const v = chargeView({ fd: false, pdu: pdu(), pct: 40, railAvg: avg(5), now });
    expect(v).toEqual({ charging: true, amps: null, to80Min: null, tail: false, issues: [] });
  });
});

describe('packViews — 배터리 상세 표', () => {
  const p = (o: Parameters<typeof pdu>[0] = {}) => ({ ...pdu(o), tempPdu: 31, tempPs: 35 }) as PduState;
  it('왼쪽·오른쪽을 바꾸지 않고, 전류는 충전을 + 로 보인다', () => {
    const [l, r] = packViews(p({ l: -6.7, r: 1.2 }), [{ pct: 78 }, { pct: 76 }], true);
    expect(l).toEqual({ detected: true, pct: 78, volt: 54, amps: 6.7, temp: 31, state: 'charging' });
    expect(r).toEqual({ detected: true, pct: 76, volt: 54, amps: -1.2, temp: 35, state: 'not-charging' });
  });
  it('충전 중이 아니면 회생 전류가 들어와도 사용 중이다', () => { expect(packViews(p({ l: -3 }), [{ pct: 50 }, { pct: 50 }], false)[0].state).toBe('in-use'); });
  it('100% 면 완충', () => { expect(packViews(p(), [{ pct: 100 }, { pct: 90 }], false).map((x) => x.state)).toEqual(['full', 'in-use']); });
  it('인식 안 된 팩은 값이 없고, 전류 값 없음(327.67)은 비운다', () => {
    const [l, r] = packViews(p({ l: 327.67, swR: false }), [{ pct: 50 }, { pct: 0 }], false);
    expect(l.amps).toBeNull();
    expect(r).toEqual({ detected: false, pct: null, volt: null, amps: null, temp: null, state: null });
  });
  it('PDU 값이 아직 없으면 둘 다 비운다', () => { expect(packViews(undefined, undefined, false).every((x) => !x.detected)).toBe(true); });
});

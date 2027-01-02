import { describe, expect, it, vi } from 'vitest';

vi.mock('@/lib/i18n', () => ({ t: (k: string) => k }));
import { joyLinkCard, rttCard } from '@/lib/blackboxLink';
import type { BlackboxSession } from '@/lib/blackbox';

const NAMES = ['joy.l_ud', 'joy.l_rl', 'joy.r_ud', 'joy.r_rl', 'link.owner', 'link.joy.age_ms', 'link.joy.rx_hz',
  'link.joy.lost_hz', 'link.joy.late_hz', 'link.joy.reordered_hz', 'link.joy.delay_ms', 'link.rtt_srtt_ms',
  'link.gw.rtt_ms', 'link.gw.lost', 'link.wifi.signal_dbm'];

function frame(v: Record<string, number>, names = NAMES): BlackboxSession {
  const base: Record<string, number> = {
    'link.owner': 0, 'link.joy.age_ms': -1, 'link.joy.rx_hz': 0, 'link.joy.lost_hz': -1, 'link.joy.late_hz': -1,
    'link.joy.reordered_hz': -1, 'link.joy.delay_ms': -1, 'link.rtt_srtt_ms': -1, 'link.gw.rtt_ms': 1, 'link.gw.lost': 0,
  };
  const all = { ...base, ...v };
  return {
    cols: new Map(names.map((n, i) => [n, i])), numCols: names.length, frameCount: 1,
    data: Float32Array.from(names.map((n) => all[n] ?? 0)),
  } as unknown as BlackboxSession;
}

describe('joyLinkCard', () => {
  it('SDK 제어(앱 조종 세션 없음, JOYData 안 씀) — "-", 끊김 아님', () => {
    expect(joyLinkCard(frame({}), 0)).toEqual({ v: '-', tone: 'none' });
  });
  it('앱이 제어권만 쥐고 스틱을 놓음(프레임 안 옴, age 커짐) — 끊김 아님', () => {
    const c = joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 8000, 'link.joy.lost_hz': 0, 'link.joy.late_hz': 0 }), 0);
    expect(c.tone).not.toBe('bad');
    expect(c.v).toBe('대기');
  });
  it('SDK 제어 중 앱이 관전(owner 아님)·오래전 스틱 값 0 — "-"', () => {
    expect(joyLinkCard(frame({ 'link.joy.age_ms': 60000 }), 0).v).toBe('-');
  });
  it('스틱을 민 채 0.3 s 안 — 정상', () => {
    expect(joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 250, 'joy.l_ud': 0.6, 'link.joy.rx_hz': 30, 'link.joy.lost_hz': 0, 'link.joy.late_hz': 0 }), 0).tone).toBe('ok');
  });
  it('스틱을 민 채 0.3~0.5 s — 노랑 지연(레코더가 끊김 로그·자동 저장을 하는 구간)', () => {
    expect(joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 400, 'joy.l_ud': 0.6 }), 0)).toEqual({ v: '지연 0.4s', tone: 'warn' });
  });
  it('스틱을 민 채 0.5 s 넘게 끊김 — 빨강', () => {
    const c = joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 1900, 'joy.l_ud': 0.6 }), 0);
    expect(c).toEqual({ v: '끊김 1.9s', tone: 'bad' });
  });
  it('세션이 닫혀 owner 0 이 돼도 스틱을 민 채 끊겼으면 빨강', () => {
    expect(joyLinkCard(frame({ 'link.joy.age_ms': 2500, 'joy.r_rl': -0.4 }), 0).tone).toBe('bad');
  });
  it('Network 가 조종자 이탈로 0 으로 끊음(age -1) — 끊김 아님', () => {
    expect(joyLinkCard(frame({ 'joy.l_ud': 0 }), 0).tone).not.toBe('bad');
  });
  it('손실 한두 장(10 % 미만)은 정상', () => {
    expect(joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 20, 'link.joy.rx_hz': 38, 'link.joy.lost_hz': 2, 'link.joy.late_hz': 0 }), 0))
      .toEqual({ v: '38/s', tone: 'ok' });
  });
  it('손실·늦음 10 % 이상 — 노랑, 정상 — 초당 수', () => {
    expect(joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 20, 'link.joy.rx_hz': 32, 'link.joy.lost_hz': 8, 'link.joy.late_hz': 0 }), 0))
      .toEqual({ v: '손실 8', tone: 'warn' });
    expect(joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 20, 'link.joy.rx_hz': 40, 'link.joy.lost_hz': 0, 'link.joy.late_hz': 0 }), 0))
      .toEqual({ v: '40/s', tone: 'ok' });
  });
  it('옛 40 B 앱(손실 모름 -1) — 받은 수만', () => {
    expect(joyLinkCard(frame({ 'link.owner': 1, 'link.joy.age_ms': 20, 'link.joy.rx_hz': 40 }), 0).v).toBe('40/s');
  });
  it('채널 없는 옛 녹화 — "-"', () => {
    expect(joyLinkCard(frame({}, ['joy.l_ud']), 0).v).toBe('-');
  });
});

describe('rttCard', () => {
  it('앱 조종 세션 없음(SDK 제어) — "-"', () => {
    expect(rttCard(frame({}), 0)).toEqual({ v: '-', tone: 'none' });
  });
  it('300 ms 노랑, 500 ms 빨강', () => {
    expect(rttCard(frame({ 'link.rtt_srtt_ms': 12 }), 0)).toEqual({ v: '12 ms', tone: 'ok' });
    expect(rttCard(frame({ 'link.rtt_srtt_ms': 320 }), 0).tone).toBe('warn');
    expect(rttCard(frame({ 'link.rtt_srtt_ms': 640 }), 0).tone).toBe('bad');
  });
  it('채널 없는 옛 녹화 — "-"', () => {
    expect(rttCard(frame({}, ['joy.l_ud']), 0).v).toBe('-');
  });
});

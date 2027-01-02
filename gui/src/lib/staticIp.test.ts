import { describe, expect, it } from 'vitest';
import { checkStaticIp, maskToPrefix, prefixToMask, sameNet, suggestStaticIp } from './staticIp';

describe('staticIp', () => {
  it('마스크 ↔ 접두 길이', () => {
    expect(maskToPrefix('255.255.255.0')).toBe(24);
    expect(maskToPrefix('255.255.0.0')).toBe(16);
    expect(maskToPrefix('255.255.255.252')).toBe(30);
    expect(maskToPrefix('255.0.255.0')).toBeNull();
    expect(maskToPrefix('255.255.255')).toBeNull();
    expect(prefixToMask(24)).toBe('255.255.255.0');
    expect(prefixToMask(20)).toBe('255.255.240.0');
  });

  it('제안 — 로봇과 같은 /24(사설 대역일 때만), 게이트웨이 .1, 번호 .50~.99', () => {
    expect(suggestStaticIp('192.168.0.10')).toEqual({ address: '192.168.0.50', mask: '255.255.255.0', gateway: '192.168.0.1' });
    expect(suggestStaticIp('10.0.4.21')).toEqual({ address: '10.0.4.50', mask: '255.255.255.0', gateway: '10.0.4.1' });
    expect(suggestStaticIp('10.0.4.50').address).toBe('10.0.4.51');
    expect(suggestStaticIp(null).address).toBe('192.168.0.50');
    expect(suggestStaticIp('rbq.local').address).toBe('192.168.0.50');
    expect(suggestStaticIp('127.0.0.1')).toEqual({ address: '192.168.0.50', mask: '255.255.255.0', gateway: '192.168.0.1' });
    expect(suggestStaticIp('203.0.113.7').address).toBe('192.168.0.50');
    expect(suggestStaticIp('172.20.1.10').address).toBe('172.20.1.50');
  });

  it('제안 번호는 기기(seed)마다 다르고, 같은 기기는 늘 같다', () => {
    const host = (seed: string) => Number(suggestStaticIp('192.168.0.10', seed).address.split('.')[3]);
    const seeds = Array.from({ length: 40 }, (_, i) => (i * 2654435761 >>> 0).toString(16));
    const hosts = seeds.map(host);
    expect(hosts.every((h) => h >= 50 && h <= 99)).toBe(true);
    expect(new Set(hosts).size).toBeGreaterThan(20);
    expect(host('a1b2c3d4')).toBe(host('a1b2c3d4'));
    const onRobot = seeds.find((s) => host(s) === 60)!;
    expect(suggestStaticIp('192.168.0.60', onRobot).address).toBe('192.168.0.61');
  });

  it('같은 망 판정 — 마스크 기준, 틀린 값은 모름', () => {
    expect(sameNet('192.168.0.50', '192.168.0.10', '255.255.255.0')).toBe(true);
    expect(sameNet('10.0.0.50', '192.168.0.10', '255.255.255.0')).toBe(false);
    expect(sameNet('192.168.1.50', '192.168.0.10', '255.255.0.0')).toBe(true);
    expect(sameNet('192.168.0.', '192.168.0.10', '255.255.255.0')).toBeNull();
    expect(sameNet('192.168.0.50', '192.168.0.10', '255.0.255.0')).toBeNull();
  });

  it('맞는 값 → 셸에 넘길 모양', () => {
    expect(checkStaticIp(' 192.168.0.50 ', '255.255.255.0', '192.168.0.1'))
      .toEqual({ ok: { mode: 'manual', address: '192.168.0.50', prefix: 24, gateway: '192.168.0.1' } });
    expect(checkStaticIp('192.168.0.50', '255.255.255.0', '')).toEqual({ ok: { mode: 'manual', address: '192.168.0.50', prefix: 24 } });
  });

  it('틀린 값은 이유를 말한다', () => {
    expect(checkStaticIp('192.168.0.256', '255.255.255.0', '')).toHaveProperty('error');
    expect(checkStaticIp('192.168.0.50', '255.0.255.0', '')).toHaveProperty('error');
    expect(checkStaticIp('192.168.0.0', '255.255.255.0', '')).toHaveProperty('error');
    expect(checkStaticIp('192.168.0.255', '255.255.255.0', '')).toHaveProperty('error');
    expect(checkStaticIp('192.168.0.50', '255.255.255.0', '192.168.1.1')).toHaveProperty('error');
    expect(checkStaticIp('192.168.0.50', '255.255.255.0', '192.168.0.50')).toHaveProperty('error');
    expect(checkStaticIp('192.168.0.50', '255.255.255.0', 'router')).toHaveProperty('error');
  });
});

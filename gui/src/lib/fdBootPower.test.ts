import { describe, expect, it } from 'vitest';
import { normalizeFdBootPower } from '@/lib/fdBootPower';

describe('normalizeFdBootPower', () => {
  it('포트마다 풀업 여부', () => {
    const boot = normalizeFdBootPower({ pdu_fd_boot: { ports: [{ index: 14, name: 'ARM_48V', pull_up: true }, { index: 0, name: 'LAN_12V_1', pull_up: false }, { index: 3 }] } });
    expect([...boot!]).toEqual([[14, true], [0, false]]);
  });
  it('이 기능이 없는 로봇 — 모양이 다르면 null', () => {
    expect(normalizeFdBootPower({ error: 'not found' })).toBeNull();
    expect(normalizeFdBootPower(null)).toBeNull();
  });
});

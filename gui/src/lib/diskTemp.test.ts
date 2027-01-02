import { describe, expect, it } from 'vitest';
import { diskTemp } from './diskTemp';

const D = { mount: '/', device: '/dev/nvme0n1p2', fs: 'ext4', total_kb: 100, avail_kb: 50 };

describe('diskTemp — 저장장치 온도', () => {
  it('드라이브가 알린 경고 온도 10 °C 전부터 주황', () => {
    expect(diskTemp({ ...D, temp_c: 63.9, temp_high: 99.9, temp_crit: 109.9 })).toEqual({ text: '64 °C', hot: false });
    expect(diskTemp({ ...D, temp_c: 90, temp_high: 99.9 })?.hot).toBe(true);
    expect(diskTemp({ ...D, temp_c: 76, temp_crit: 85 })?.hot).toBe(true);
  });
  it('한계를 모르면 색 없이, 온도가 없으면(옛 로봇) 아무것도', () => {
    expect(diskTemp({ ...D, temp_c: 95 })).toEqual({ text: '95 °C', hot: false });
    expect(diskTemp(D)).toBeNull();
    expect(diskTemp(undefined)).toBeNull();
  });
});

import { describe, expect, it } from 'vitest';
import { looksBatteryless } from './deviceBattery.web';

const none = { level: 1, charging: true, chargingTime: 0, dischargingTime: Infinity };

describe('looksBatteryless', () => {
  it('배터리 없는 PC(브라우저 기본값)를 알아본다', () => { expect(looksBatteryless(none)).toBe(true); });
  it('하나라도 다르면 배터리가 있는 기기다', () => {
    expect(looksBatteryless({ ...none, level: 0.99, chargingTime: 600 })).toBe(false);
    expect(looksBatteryless({ ...none, charging: false, chargingTime: Infinity, dischargingTime: 9000 })).toBe(false);
    expect(looksBatteryless({ ...none, charging: false })).toBe(false);
    expect(looksBatteryless({ ...none, chargingTime: Infinity })).toBe(false);
  });
});

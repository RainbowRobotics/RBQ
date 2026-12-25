import { describe, it, expect } from 'vitest';
import { normalizeArmBootCheck } from './armBootCheck';

describe('normalizeArmBootCheck', () => {
  it('reads the GET body', () => {
    expect(normalizeArmBootCheck({ arm_boot_check: { enabled: false, default: false, board: 'UPX-MTL01', can_fd: true }, status: 'ok' }))
      .toEqual({ enabled: false, def: false, board: 'UPX-MTL01', canFd: true });
  });
  it('reads the inner object and an i12 default', () => {
    expect(normalizeArmBootCheck({ enabled: true, default: true, board: 'UPX-ADLP01', can_fd: false }))
      .toEqual({ enabled: true, def: true, board: 'UPX-ADLP01', canFd: false });
  });
  it('refuses another shape', () => {
    expect(normalizeArmBootCheck(null)).toBeNull();
    expect(normalizeArmBootCheck({ arm_boot_check: { enabled: 'yes' } })).toBeNull();
    expect(normalizeArmBootCheck({ error: 'not found' })).toBeNull();
  });
});

import { describe, expect, it, vi } from 'vitest';

vi.mock('@/store/gamepad', () => ({ useGamepad: {}, useHasPhysicalGamepad: () => false, resolveHasPhysicalGamepad: () => false }));
vi.mock('@/store/settings', () => ({ useSettings: {} }));
vi.mock('@/lib/platformInfo', () => ({ getSteamOSCached: () => false, getDeckGamingCached: () => false }));
vi.mock('@/lib/keyboard/mode', () => ({ pickInputMode: () => 'touch', keyboardDrive: () => true, isPcEnvironment: () => true }));

import { getKeyboardDriveNow, getPadDriveNow, onPadDriveChange, setControlScreenActive, setMenuOpen } from './inputMode';

describe('창이 뜬 동안의 입력', () => {
  it('조종 화면이어도 로봇에 안 나가고, 닫으면 돌아온다 — 나가는 순간을 매니저가 안다(축을 놓는다)', () => {
    setControlScreenActive(true);
    const seen = vi.fn();
    const off = onPadDriveChange(seen);
    setMenuOpen(true);
    expect(getPadDriveNow()).toBe(false);
    setMenuOpen(false);
    expect(getPadDriveNow()).toBe(true);
    expect(seen.mock.calls).toEqual([[false], [true]]);
    off();
    setControlScreenActive(false);
  });
});

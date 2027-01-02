import { describe, expect, it } from 'vitest';
import { isJoyDefault, joyDefaults, JOY_DEFAULTS } from './joystickDefaults';

describe('조이스틱 · 게임패드 처음 값', () => {
  it('일반 사용자는 안전 버튼만, 개발자 레벨은 전체 버튼 전송이 켜진 값이 처음 값이다', () => {
    expect(joyDefaults(1).gpAllButtons).toBe(false);
    expect(joyDefaults(2).gpAllButtons).toBe(true);
    expect(joyDefaults(3).gpAllButtons).toBe(true);
  });
  it('하나라도 다르면 처음 값이 아니다', () => {
    expect(isJoyDefault(joyDefaults(1), 1)).toBe(true);
    for (const [k, v] of Object.entries({ sensitivity: 1, deadzone: 1, gpUiMode: 'virtual', gpSensitivity: 1, gpDeadzone: 1, gpAllButtons: true, gpOneStick: true, gpCruise: true, gpPublishHz: 10 }))
      expect(isJoyDefault({ ...JOY_DEFAULTS, [k]: v }, 1), k).toBe(false);
  });
  it('스토어의 다른 값이 섞여 있어도 이 탭의 값만 본다', () => {
    expect(isJoyDefault({ ...joyDefaults(2), wakeLock: false } as never, 2)).toBe(true);
  });
});

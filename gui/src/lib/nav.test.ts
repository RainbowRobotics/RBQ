import { describe, it, expect, vi, beforeEach } from 'vitest';

const calls: string[] = [];
let dismissable = true;
vi.mock('expo-router', () => ({
  router: {
    canDismiss: () => dismissable,
    dismissAll: () => calls.push('dismissAll'),
    push: (p: string) => calls.push(`push ${p}`),
    replace: (p: string) => calls.push(`replace ${p}`),
  },
}));

import { goFromHub } from './nav';

describe('goFromHub', () => {
  beforeEach(() => { calls.length = 0; });

  it('쌓인 화면을 닫고 그 위에 하나만 얹는다(로고 메뉴로 옮겨 다녀도 안 쌓임)', () => {
    dismissable = true;
    goFromHub('/settings');
    expect(calls).toEqual(['dismissAll', 'push /settings']);
  });

  it('맨 아래(허브)에서는 그대로 얹는다', () => {
    dismissable = false;
    goFromHub('/dashboard');
    expect(calls).toEqual(['push /dashboard']);
  });
});

import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount } from '@/testing/miniReact';

vi.mock('react-native', () => ({
  View: 'View', Text: 'Text', Pressable: 'Pressable', ScrollView: 'ScrollView', Modal: 'RNModal',
  Animated: { View: 'AView', Value: class {}, timing: () => ({ start: () => {} }) },
  Platform: { OS: 'web' }, StyleSheet: { create: (s: unknown) => s },
}));
vi.mock('expo-router', () => ({ useRouter: () => ({ push: vi.fn() }) }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {} }) }));
vi.mock('@/rb/components/RBToast', () => ({ RBSimpleToast: 'RBSimpleToast' }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/ui/overlays', () => ({ MODAL_ORIENTATIONS: [] }));

import { useRobot } from '@/store/robot';
import type { LogLevel } from '@/types/robot';
import { LogBadge } from './LogBadge';
import { LogToasts } from './LogToasts';

type M = ReturnType<typeof mount>;
const log = (level: LogLevel, msg: string, n = 1) => {
  for (let i = 0; i < n; i++) useRobot.getState().pushLog({ ts: '', process: 'App', level, msg });
};
const toasts = (m: M) => { m.update(); return findAll(m.tree, (e) => !!e.props.toast).map((e) => `${e.props.toast.msg}×${e.props.toast.count}`); };
const badge = (m: M) => { m.update(); return findAll(m.tree, (e) => !!e.props.accessibilityLabel)[0].props; };

describe.each([['차기 전', 10], ['가득 찬 뒤', 250]])('경고 링이 %s', (_n, old) => {
  beforeEach(() => log('ERROR', '옛 오류', old));

  it('새 오류만 토스트로 뜬다 — 화면을 옮겨 다시 만들어져도, 온 만큼만', () => {
    for (let screen = 0; screen < 2; screen++) {
      const m = mount(() => LogToasts());
      expect(toasts(m)).toEqual([]);
      log('WARNING', '경고');
      expect(toasts(m)).toEqual([]);
      log('ERROR', 'E-Stop 전송 실패');
      expect(toasts(m)).toEqual(['E-Stop 전송 실패×1']);
      log('ERROR', 'E-Stop 전송 실패', 2);
      expect(toasts(m)).toEqual(['E-Stop 전송 실패×3']);
      m.unmount();
    }
  });

  it('배지는 확인한 뒤 새로 온 것만 세고, 누를 때마다 토스트도 지워진다', () => {
    const b = mount(LogBadge); const m = mount(() => LogToasts());
    for (const msg of ['오류 1', '오류 2']) {
      badge(b).onPress();
      expect(badge(b).accessibilityLabel).toBe('새 경고 0');
      expect(toasts(m)).toEqual([]);
      log('ERROR', msg);
      expect(badge(b).accessibilityLabel).toBe('새 경고 1');
      expect(toasts(m)).toEqual([`${msg}×1`]);
      badge(b).onPress();
    }
    b.unmount(); m.unmount();
  });
});

it('안 본 경고가 링보다 많으면 배지는 99+ 로 그대로 둔다', () => {
  const b = mount(LogBadge);
  badge(b).onPress();
  log('WARNING', '경고', 450);
  expect(badge(b).accessibilityLabel).toBe('새 경고 99+');
  b.unmount();
});

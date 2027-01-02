import { describe, expect, it, vi } from 'vitest';
import { findAll, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ os: 'android' }));
vi.mock('react-native', () => ({
  Platform: { get OS() { return h.os; } }, View: 'View', Text: 'Text', Pressable: 'Pressable', ScrollView: 'ScrollView',
  Modal: 'RNModal', KeyboardAvoidingView: 'KeyboardAvoidingView',
  StyleSheet: { create: (s: unknown) => s, absoluteFill: {}, flatten: (s: unknown) => Object.assign({}, ...[s].flat(9)) },
}));
vi.mock('react-native-safe-area-context', () => ({ useSafeAreaInsets: () => ({}) }));
vi.mock('react-native-reanimated', () => {
  const anim = { duration: () => anim };
  return { default: { View: 'Animated.View' }, FadeIn: anim, FadeInUp: anim, FadeOut: anim };
});
vi.mock('react-native-gesture-handler', () => ({ GestureHandlerRootView: 'GestureHandlerRootView' }));
vi.mock('expo-linear-gradient', () => ({ LinearGradient: 'LinearGradient' }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {} }) }));
vi.mock('@/components/anim', () => ({ unfoldDown: {}, foldUp: {}, unfoldUp: {}, foldDown: {}, popIn: {}, popOut: {} }));
vi.mock('@/components/DoneToast', () => ({ DoneToast: 'DoneToast' }));

import { Popover } from './overlays';

const z = (e: { props: Record<string, any> }) => Object.assign({}, ...[e.props.style].flat(9)).zIndex ?? 0;
const open = (os: string) => {
  h.os = os;
  return mount(() => Popover({ onClose() {}, children: '내용', style: { left: 0, bottom: 60 } })).tree;
};

describe('Popover — 아래 알림', () => {
  it.each(['android', 'ios'])('%s: 창 안에도 그려 창 위에 보이고, 밑의 단추를 막지 않는다', (os) => {
    const [root] = findAll(open(os), (e) => e.type === 'GestureHandlerRootView');
    const layers = [root.props.children].flat(9).flatMap((e: any) => (e.type === 'Animated.View' || e.type === 'View' ? [e] : [e.props.children].flat(9)));
    const toast = layers.find((e: any) => findAll(e, (x) => x.type === 'DoneToast').length);
    expect(toast).toBeTruthy();
    expect(toast.props.pointerEvents).toBe('none');
    for (const other of layers) if (other !== toast) expect(z(toast)).toBeGreaterThan(z(other));
  });

  it('web: 창이 화면 안에 그려져 루트의 알림이 이미 위에 있다 — 두 번 그리지 않는다', () => {
    expect(findAll(open('web'), (e) => e.type === 'DoneToast')).toHaveLength(0);
  });
});

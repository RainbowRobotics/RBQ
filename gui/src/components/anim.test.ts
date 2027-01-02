import { beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({ os: 'web' }));
vi.mock('react-native', () => ({ Platform: { get OS() { return h.os; } }, Pressable: 'Pressable', View: 'View' }));
vi.mock('react-native-reanimated', () => {
  class Keyframe { duration() { return this; } }
  const preset = { duration: () => preset };
  return { default: { createAnimatedComponent: (x: unknown) => x }, Keyframe, FadeIn: preset, FadeInUp: preset, Easing: { out: () => 0, cubic: 0 } };
});

const entering = async () => {
  const [{ Keyframe }, a] = await Promise.all([import('react-native-reanimated'), import('./anim')]);
  return [a.unfoldDown, a.unfoldUp, a.popIn].map((x) => x instanceof Keyframe);
};

describe('등장 효과', () => {
  beforeEach(() => vi.resetModules());
  it('웹: Keyframe 을 쓰지 않는다 — 화면이 잠깐 멈춰도 창이 보인다', async () => {
    h.os = 'web';
    expect(await entering()).toEqual([false, false, false]);
  });
  it.each(['ios', 'android'])('%s: 펼쳐지는 Keyframe 그대로', async (os) => {
    h.os = os;
    expect(await entering()).toEqual([true, true, true]);
  });
});

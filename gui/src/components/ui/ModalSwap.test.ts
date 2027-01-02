import { createElement as h, Fragment, type ReactNode } from 'react';
// @ts-expect-error
import { renderToStaticMarkup } from 'react-dom/server';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { describe, expect, it, vi } from 'vitest';

const { pass, seen } = vi.hoisted(() => ({
  pass: ({ children }: { children?: ReactNode }) => children ?? null,
  seen: { scrolls: 0, outside: [] as boolean[] },
}));
vi.mock('react-native', async () => ({
  Platform: { OS: 'ios' }, StyleSheet: { create: (s: unknown) => s, absoluteFill: {} },
  View: pass, Text: pass, KeyboardAvoidingView: pass,
  ScrollView: ({ children }: { children?: ReactNode }) => { seen.scrolls++; return children ?? null; },
  Pressable: ({ onPress }: { onPress?: unknown }) => { seen.outside.push(!!onPress); return null; },
  Modal: ({ children }: { children?: ReactNode }) => h('rn-modal', null, children),
}));
vi.mock('react-native-safe-area-context', () => ({ useSafeAreaInsets: () => ({ left: 0, right: 0, top: 0, bottom: 0 }) }));
vi.mock('react-native-reanimated', () => {
  const anim = { duration: () => anim };
  return { default: { View: pass }, FadeIn: anim, FadeInUp: anim, FadeOut: anim };
});
vi.mock('react-native-gesture-handler', () => ({ GestureHandlerRootView: pass }));
vi.mock('expo-linear-gradient', () => ({ LinearGradient: pass }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {} }) }));
vi.mock('@/components/DoneToast', () => ({ DoneToast: () => null }));
vi.mock('@/components/anim', () => ({ unfoldDown: 0, foldUp: 0, unfoldUp: 0, foldDown: 0, popIn: 0, popOut: 0 }));

import { Modal, ModalSwap } from './overlays';

const html = (el: ReactNode): string => renderToStaticMarkup(el);
const frames = (el: ReactNode) => (html(el).match(/<rn-modal>/g) ?? []).length;
const win = (name: string, inner?: ReactNode) => h(Modal, { onClose: () => {}, children: h(Fragment, null, h(name), inner) });

describe('ModalSwap — 창을 바꿔 끼워도 틀(RN Modal)은 하나', () => {
  it('Modal 을 혼자 쓰면 틀이 하나 뜬다', () => {
    expect(frames(win('x-a'))).toBe(1);
  });
  it('안의 창은 틀을 다시 띄우지 않는다 — 어느 창이 들어와도 틀은 ModalSwap 것 하나', () => {
    expect(frames(h(ModalSwap, null, win('x-a')))).toBe(1);
    expect(html(h(ModalSwap, null, win('x-b')))).toBe('<rn-modal><x-b></x-b></rn-modal>');
  });
  it('안이 비면 틀도 없다', () => {
    expect(html(h(ModalSwap, null, null))).toBe('');
    expect(html(h(ModalSwap, null, false))).toBe('');
  });
  it('스크롤·바깥 누르기·높이는 안의 창 것을 쓴다', () => {
    const draw = (props: object) => {
      seen.scrolls = 0; seen.outside = [];
      html(h(ModalSwap, null, h(Modal, { onClose: () => {}, children: null, ...props })));
      return { scrolls: seen.scrolls, closes: seen.outside.includes(true) };
    };
    expect(draw({})).toEqual({ scrolls: 1, closes: true });
    expect(draw({ dismissable: false })).toEqual({ scrolls: 1, closes: false });
    expect(draw({ fit: true })).toEqual({ scrolls: 0, closes: true });
  });
  it('창이 여는 창(확인 등)은 보통 Modal 로 뜬다 — 틀 안에 자식 틀 하나', () => {
    expect(html(h(ModalSwap, null, win('x-a', win('x-ask')))))
      .toBe('<rn-modal><x-a></x-a><rn-modal><x-ask></x-ask></rn-modal></rn-modal>');
  });
});

describe('시뮬 게임 창은 틀 하나(ModalSwap) 안에서 바뀐다', () => {
  const home = readFileSync(fileURLToPath(new URL('../../app/index.tsx', import.meta.url)), 'utf8');
  it('순위·레벨 지도·클리어 창이 모두 같은 ModalSwap 안에 있다', () => {
    const inside = home.match(/<ModalSwap>([\s\S]*?)<\/ModalSwap>/g) ?? [];
    expect(inside).toHaveLength(1);
    for (const w of ['<SimRank ', '<SimLevelMap ', '<SimResult ']) {
      expect(inside[0], `${w}… 가 ModalSwap 밖에 있다`).toContain(w);
      expect(home.split(w)).toHaveLength(2);
    }
  });
  it('결과 창은 그릴 레벨이 있을 때만 넣는다 — 아무것도 안 그리면 빈 틀이 조종 화면을 막는다', () => {
    expect(home).toContain('result && simCourse && levelById(simCourse.map) ? (');
  });
});

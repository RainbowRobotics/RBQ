import { beforeEach, describe, expect, it, vi } from 'vitest';
import { mount, press, text } from '@/testing/miniReact';
import type { GamepadProfile } from '@/lib/gamepad/profiles';

const h = vi.hoisted(() => ({
  axes: undefined as undefined | ((e: unknown) => void), btn: undefined as undefined | ((e: unknown) => void), saved: [] as unknown[],
}));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', ScrollView: 'ScrollView', Platform: { OS: 'android' }, StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/overlays', () => ({ Modal: 'Modal' }));
vi.mock('@/components/BackNav', () => ({ usePadBackOff: () => {} }));
vi.mock('@/lib/gamepad/input', () => ({ gamepadInput: { onAxes: (f: never) => { h.axes = f; return () => {}; }, onButton: (f: never) => { h.btn = f; return () => {}; } } }));
vi.mock('@/lib/gamepad/manager', () => ({ refreshProfile: () => {} }));
vi.mock('@/store/gamepadProfiles', () => ({ useGamepadProfiles: { getState: () => ({ setProfile: (_d: string, p: unknown) => h.saved.push(p) }) } }));

import { GamepadRemapWizard } from './GamepadRemapWizard';

const SKIP = '이 컨트롤 없음 — 건너뛰기';

describe('매핑 마법사 [뒤로] — 그 단계를 새로 잡는다', () => {
  let m: ReturnType<typeof mount>;
  let now = 0;
  const push = (code: number, v: number) => { now += 1000; h.axes!({ deviceId: 1, axes: { [code]: v } }); m.update(); };
  const key = (keyCode: number) => { now += 1000; h.btn!({ deviceId: 1, down: true, repeat: 0, keyCode, label: '' }); m.update(); };
  const back = () => { press(m.tree, '뒤로'); m.update(); };
  const step = () => Number(/(\d+)\/12/.exec(text(m.tree))?.[1]);
  const saveRest = () => {
    while (!text(m.tree).includes('완료!')) { press(m.tree, SKIP); m.update(); }
    press(m.tree, '이 기기 전용 프로파일로 저장');
    return h.saved.pop() as GamepadProfile;
  };
  beforeEach(() => {
    vi.spyOn(Date, 'now').mockImplementation(() => now);
    m = mount(() => GamepadRemapWizard({ dev: { id: 1, name: 'pad', descriptor: 'd' } as never, onClose: () => {} }));
  });

  it('반대로 민 스틱을 뒤로 가서 바로 밀면 부호가 바르게 저장된다', () => {
    push(1, 1);
    expect(step()).toBe(2);
    back();
    push(1, -1);
    expect(step()).toBe(2);
    const p = saveRest();
    expect(p.axes.ly).toBe(1);
    expect(p.invert?.ly).toBeFalsy();
  });
  it('잘못 누른 버튼은 뒤로 가면 지워진다', () => {
    for (let i = 0; i < 8; i++) { press(m.tree, SKIP); m.update(); }
    key(97);
    back();
    key(96);
    expect(saveRest().buttons).toEqual({ 96: 'A' });
  });
  it('십자키가 축으로 오는 기기도 뒤로 가서 다시 잡힌다', () => {
    for (let i = 0; i < 4; i++) { press(m.tree, SKIP); m.update(); }
    push(16, -1);
    expect(step()).toBe(7);
    back();
    push(17, 1);
    expect(step()).toBe(7);
    expect(saveRest().axes).toMatchObject({ hatY: 17 });
  });
});

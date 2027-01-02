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
    h.axes!({ deviceId: 1, axes: {} });
    press(m.tree, '이 기기 전용 프로파일로 저장');
    return h.saved.pop() as GamepadProfile;
  };
  beforeEach(() => {
    vi.spyOn(Date, 'now').mockImplementation(() => now);
    m = mount(() => GamepadRemapWizard({ dev: { id: 1, name: 'pad', descriptor: 'd', keys: [], axes: [] } as never, onClose: () => {} }));
    h.axes!({ deviceId: 1, axes: { 1: 0, 16: 0, 17: 0 } });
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

describe('손을 안 대도 값이 있는 축(트리거·윈도우 십자키)을 스틱으로 잡지 않는다', () => {
  let m: ReturnType<typeof mount>;
  let now = 0;
  const open = (standard?: boolean) => { m = mount(() => GamepadRemapWizard({ dev: { id: 1, name: 'pad', descriptor: 'd', sources: 0, keys: [], axes: [], standard } as never, onClose: () => {} })); };
  const frame = (axes: number[]) => { now += 16; h.axes!({ deviceId: 1, axes: Object.fromEntries(axes.map((v, i) => [i, v])) }); m.update(); };
  const swing = (rest: number[], code: number, to: number) => {
    for (let k = 1; k <= 18; k++) frame(rest.map((v, i) => (i === code ? (to * k) / 18 : v)));
    frame(rest);
    now += 1000;
  };
  const finish = () => {
    while (!text(m.tree).includes('완료!')) { press(m.tree, SKIP); m.update(); }
    press(m.tree, '이 기기 전용 프로파일로 저장'); m.update();
    return h.saved.pop() as GamepadProfile | undefined;
  };
  beforeEach(() => {
    h.saved.length = 0;
    vi.spyOn(Date, 'now').mockImplementation(() => now);
    open();
  });

  it.each([
    ['리눅스 — 트리거 축 4·5 가 쉴 때 -1', [0, 0, 0, 0, -1, -1, 0, 0], { ly: 1, lx: 0, ry: 3, rx: 2 }],
    ['리눅스 — 트리거가 스틱 사이(2·5)에 끼어 쉴 때 -1', [0, 0, -1, 0, 0, -1, 0, 0], { ly: 1, lx: 0, ry: 4, rx: 3 }],
    ['윈도우 — 십자키 축 9 가 쉴 때 1.29', [0, 0, 0, 0, 0, 0, 0, 0, 0, 9 / 7], { ly: 1, lx: 0, ry: 5, rx: 2 }],
  ])('%s', (_name, rest, real) => {
    swing(rest, real.ly, -1); swing(rest, real.lx, 1); swing(rest, real.ry, -1); swing(rest, real.rx, 1);
    const p = finish()!;
    expect(p.axes).toMatchObject(real);
    expect(p.invert).toBeUndefined();
    expect(p.restChecked).toBe(true);
  });

  it('윈도우 십자키(한 축에 여덟 방향)는 아래(0.14)를 오래 눌러도 십자키 축으로 잡지 않는다 — 놓으면 1.29 라 저장이 늘 막힌다', () => {
    const rest = [0, 0, 0, 0, 9 / 7];
    swing(rest, 1, -1); swing(rest, 0, 1); swing(rest, 3, -1); swing(rest, 2, 1);
    for (let i = 0; i < 40; i++) frame([0, 0, 0, 0, 1 / 7]);
    frame(rest);
    expect(finish()!.axes.hatY).toBeUndefined();
  });

  it('스틱을 쥔 채 연 축은 놓았다가 다시 밀면 잡힌다', () => {
    const idle = [0, 0, 0, 0];
    frame([0, -1, 0, 0]);
    frame(idle); now += 1000;
    swing(idle, 1, -1); swing(idle, 0, 1);
    expect(finish()!.axes).toMatchObject({ ly: 1, lx: 0 });
  });

  it('손을 뗐는데 잡은 축에 값이 남아 있으면 저장하지 않고 알린다 — 만지기 전엔 0 이다가 한 번 당기면 -1 로 쉬는 트리거', () => {
    const idle = [0, 0, 0, 0, -1, 0];
    frame([0, 0, 0, 0, 0, 0]); now += 1000;
    frame(idle); now += 1000;
    swing(idle, 0, 1); swing(idle, 3, -1); swing(idle, 2, 1);
    expect(finish()).toBeUndefined();
    expect(text(m.tree)).toContain('손을 뗐는데도');
  });

  it.each([
    ['브라우저가 배치를 모르는 패드면 비운다 — 기본 번호(2·3)가 트리거일 수 있다', false, -1, -1],
    ['아는 패드면 기본 번호를 쓴다', true, 2, 3],
  ])('건너뛴 스틱은 %s', (_name, standard, rx, ry) => {
    open(standard);
    const idle = [0, 0, 0, 0];
    swing(idle, 1, -1); swing(idle, 0, 1);
    expect(finish()!.axes).toMatchObject({ ly: 1, lx: 0, rx, ry });
  });
});

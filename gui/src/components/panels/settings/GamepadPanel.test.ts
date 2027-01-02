import { describe, expect, it, vi } from 'vitest';
import { findAll, mount, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ dev: false, pad: { devices: [] as unknown[], unmapped: null as unknown, active: null as unknown } }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text' }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {} }) }));
vi.mock('@/components/ui/controls', () => ({ Toggle: 'Toggle', Segmented: 'Segmented', Slider: 'Slider' }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));
vi.mock('./common', () => ({ H2: 'H2', Desc: 'Desc', TRow: 'TRow', SBtn: 'SBtn', S: {} }));
vi.mock('@/store/gamepad', () => ({ useGamepad: (f: (s: unknown) => unknown) => f(h.pad) }));
vi.mock('@/store/gamepadProfiles', () => ({ useGamepadProfiles: (f: (s: unknown) => unknown) => f({ profiles: {} }) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f({ robot: null }) }));
vi.mock('@/store/settings', () => ({ useSettings: () => ({}), useDevMode: () => h.dev }));
vi.mock('@/store/robot', () => ({ useRobot: (f: (s: unknown) => unknown) => f({ ip: 'robot' }) }));
vi.mock('@/lib/spectating', () => ({ useNotMine: () => false }));
vi.mock('@/lib/rest', () => ({ actions: {} }));
vi.mock('@/lib/gamepad/manager', () => ({ refreshProfile: () => {} }));
vi.mock('@/lib/joystickDefaults', () => ({ isJoyDefault: () => true }));

import { GamepadPanel } from './GamepadPanel';

const pad = { id: 2, name: 'Atari Controller', descriptor: 'atari', standard: false };
const open = (over: Partial<typeof h.pad>, dev = false) => {
  Object.assign(h.pad, { devices: [], unmapped: null, active: null }, over);
  h.dev = dev;
  const onWizard = vi.fn();
  const { tree } = mount(() => GamepadPanel({ onWizard }));
  return { tree, onWizard, rows: findAll(tree, (e) => e.props.nm === '매핑 마법사') };
};

describe('배치를 모르는 패드 안내', () => {
  it.each([['일반', false], ['개발자 모드', true]])('%s — 까닭을 알리고 마법사를 바로 열 수 있다', (_, dev) => {
    const { tree, rows, onWizard } = open({ unmapped: pad }, dev);
    expect(text(tree)).toContain('Atari Controller');
    expect(text(tree)).toContain('스틱과 버튼 전송을 모두 끈 상태입니다');
    expect(rows).toHaveLength(1);
    expect(rows[0].props.right.props.disabled).toBeFalsy();
    rows[0].props.right.props.onPress();
    expect(onWizard).toHaveBeenCalled();
  });

  it('아는 패드·빈 자리에서는 지금처럼 개발자 모드에만 있다', () => {
    const known = { devices: [{ ...pad, standard: true }], active: { name: 'Xbox', profileLabel: '웹 표준' } };
    expect(text(open(known).tree)).not.toContain('전송을 모두 끈');
    expect(open(known).rows).toHaveLength(0);
    expect(open({}).rows).toHaveLength(0);
    expect(open(known, true).rows).toHaveLength(1);
  });
});

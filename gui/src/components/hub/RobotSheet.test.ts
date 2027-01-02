import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, flush, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ select: vi.fn(), windows: false, networks: [] as { ssid: string }[], push: () => {}, scan: async () => {} }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', Pressable: 'Pressable', Modal: 'Modal', ScrollView: 'ScrollView', TextInput: 'TextInput', ActivityIndicator: 'Spin', Platform: { OS: 'web' }, StyleSheet: { create: (s: unknown) => s } }));
vi.mock('expo-router', () => ({ useRouter: () => ({ push: h.push }) }));
vi.mock('react-native-safe-area-context', () => ({ useSafeAreaInsets: () => ({ top: 0, bottom: 0, left: 0, right: 0 }) }));
vi.mock('expo-linear-gradient', () => ({ LinearGradient: 'LinearGradient' }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/controls', () => ({ Segmented: 'Segmented' }));
vi.mock('@/components/ui/overlays', () => ({ MODAL_ORIENTATIONS: [] }));
vi.mock('@/lib/nav', () => ({ goTop: () => {} }));
vi.mock('@/lib/desktopBridge', () => ({ isDesktop: () => true, get onWindows() { return h.windows; } }));
vi.mock('@/store/capability', () => ({ useFeatures: () => ({}) }));
vi.mock('@/store/settings', () => ({ useDevMode: () => false }));
vi.mock('@/store/robot', () => ({ useRobot: (f: (s: unknown) => unknown) => f({ conn: 'disconnected' }) }));
vi.mock('@/store/wifi', () => ({ useWifi: () => ({ networks: h.networks, scanning: false, scan: h.scan }) }));
vi.mock('@/store/robots', () => ({
  SIM_SERIAL: 'SIM', profileName: (p: { name: string }) => p.name,
  useProfiles: () => [{ serial: 'S1', name: 'one', lan: { ssid: 'RBQ_EXAMPLE' } }],
  useRobots: Object.assign((f: (s: unknown) => unknown) => f({ currentSerial: null }), { getState: () => ({ select: h.select }) }),
}));
vi.mock('@/modules/registry', () => ({ robotVersions: [], autoRobotVersion: () => null, useVisibleRobotSheetActions: () => [], staffTools: {}, robotRowActions: [], remote: {} }));

import { RobotSheet } from './RobotSheet';

const pressRobot = async () => {
  const m = mount(() => RobotSheet({ visible: true, onClose: () => {} }));
  await flush(); m.update();
  const row = findAll(m.tree, (e) => e.type === 'Tappable' && findAll(e.props.children, (x) => x.props.children === 'one').length > 0).pop()!;
  row.props.onPress();
};

describe('로봇 선택 시트 — 스캔에 안 보이는 로봇', () => {
  beforeEach(() => { h.select.mockClear(); h.windows = false; h.networks = [{ ssid: 'Office' }]; });

  it('꺼진 것이 확인됐으므로 고르지 않는다', async () => {
    await pressRobot();
    expect(h.select).not.toHaveBeenCalled();
  });
  it('윈도우는 켜진 로봇도 스캔이 놓친다 — 막지 않고 고르게 해 그 WiFi 를 다시 찾는다', async () => {
    h.windows = true;
    await pressRobot();
    expect(h.select).toHaveBeenCalledWith('S1');
  });
  it('보이면 고른다', async () => {
    h.networks = [{ ssid: 'RBQ_EXAMPLE' }];
    await pressRobot();
    expect(h.select).toHaveBeenCalledWith('S1');
  });
});

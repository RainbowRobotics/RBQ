import { expect, it, vi } from 'vitest';
import { findAll, mount, press } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ connectAll: vi.fn(), stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])) }));
vi.mock('react-native', () => ({ ...h.stub('View', 'Text', 'TextInput', 'ActivityIndicator'), Platform: { OS: 'android' }, StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/lib/robotScan', () => ({ probeAddress: async () => null, ROBOT_LAN_IP: '192.168.0.10' }));
vi.mock('@/lib/iosLocalNetwork', () => ({ probeThroughLocalNetworkPrompt: (f: () => unknown) => f(), localNetworkHint: () => '' }));
vi.mock('@/lib/desktopBridge', () => ({ isDesktop: () => false }));
vi.mock('@/lib/proxyTarget', () => ({ syncProxyTarget: async () => 'ok' }));
vi.mock('@/lib/platformInfo', () => ({ useSteamOS: () => false }));
vi.mock('@/lib/transports', () => ({ connectAll: h.connectAll, disconnectAll: () => {}, forgetSeat: () => {}, resumeCurrent: () => {} }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, getDemoBaseRobot: () => null }));
vi.mock('@/store/robots', () => ({ useRobots: { getState: () => ({}), setState: () => {} } }));
vi.mock('@/store/settings', () => {
  const s = { webrtcToken: '', wanIp: '', setLanIp: () => {}, setWanIp: () => {}, setConnProfile: () => {}, setWebrtcToken: () => {} };
  return { useSettings: { getState: () => s }, useDevMode: () => true };
});
vi.mock('@react-native-async-storage/async-storage', () => ({ default: { getItem: async () => null, setItem: async () => {}, removeItem: async () => {} } }));

import { useRobot } from '@/store/robot';
import { AddressForm } from './AddressForm';

it('비전 PC 가 따로인 로봇을 쓰다가 WAN 주소로 붙으면 영상도 그 주소로 간다', () => {
  useRobot.setState({ ip: '192.168.0.10', visionIp: '192.168.0.20' });
  const m = mount(() => AddressForm({ onDone: () => {} }));
  press(m.tree, 'WAN'); m.update();
  findAll(m.tree, (e) => e.type === 'TextInput')[0].props.onChangeText('203.0.113.5'); m.update();
  press(m.tree, '연결');
  expect(h.connectAll.mock.calls).toEqual([['203.0.113.5', '']]);
  expect(useRobot.getState().visionIp).toBe('');
});

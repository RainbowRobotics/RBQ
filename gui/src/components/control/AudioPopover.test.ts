import { expect, it, vi } from 'vitest';
import { flush, mount, press } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])), color: new Proxy({}, { get: () => '#101010' }),
  told: [] as unknown[],
}));
vi.mock('react-native', () => ({
  ...h.stub('View', 'Text', 'Pressable'), StyleSheet: { create: (s: unknown) => s }, Platform: { OS: 'android' },
}));
vi.mock('react-native-safe-area-context', () => ({}));
vi.mock('expo-router', () => ({}));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: h.color, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/ui/overlays', () => h.stub('Popover'));
vi.mock('@/components/ui/controls', () => h.stub('Select', 'Toggle', 'Slider', 'Segmented'));
vi.mock('@/components/control/ToolRail', () => h.stub('railAnchor'));
vi.mock('@/components/panels/MediaPanel', () => h.stub('RecordControl', 'SoundQuick'));
vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: {} }));
vi.mock('@/lib/ptt', () => ({
  ptt: { refreshStatus() {}, setAppVolume() {} },
  usePtt: (f: (s: unknown) => unknown) => f({ listen: false, error: null, status: null }),
}));
vi.mock('@/store/settings', () => ({ useSettings: (f: (s: unknown) => unknown) => f({ audio: { appVol: 50 } }) }));
vi.mock('@/store/robot', () => ({ useRobot: (f: (s: unknown) => unknown) => f({ ip: 'robot' }) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f({ pdu: { amp: false } }) }));
vi.mock('@/lib/rest', () => ({ actions: { pduPower: async () => { throw new Error('/api/pdu/power → 403 (not owner)'); } } }));
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.told.push(a); } }));

import { AudioBody } from './AudioPopover';

it('로봇 스피커 전원 [켜기]를 로봇이 거절하면 까닭을 알린다', async () => {
  const m = mount(() => AudioBody());
  press(m.tree, '켜기');
  await flush();
  m.unmount();
  expect(h.told).toEqual([['로봇 스피커 — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요', 'warn']]);
});

import { describe, expect, it, vi } from 'vitest';
import { flush, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ path: '/hub', offer: { kind: 'app', version: '9.9.9', mode: 'apk', rel: {} } }));
vi.mock('react-native', () => ({ AppState: { addEventListener: () => ({ remove() {} }) }, View: 'View', Text: 'Text', Pressable: 'Pressable', StyleSheet: { create: (s: unknown) => s }, Platform: { OS: 'web' } }));
vi.mock('expo-router', () => ({ usePathname: () => h.path, useRouter: () => ({}) }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
const settings = { autoUpdate: true, autoUpdateSkip: {} };
vi.mock('@/store/settings', () => ({ useSettings: Object.assign((f: (s: unknown) => unknown) => f(settings), { getState: () => settings }), useSettingsHydrated: () => true }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '', conn: 'disconnected' }), subscribe: () => () => {} } }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/autoUpdate', () => ({ checkUpdates: async () => ({ offers: [h.offer] }), offerKey: () => 'app:9.9.9' }));
vi.mock('@/lib/firmwareRelease', () => ({ downloadFirmware: () => ({}) }));
vi.mock('@/store/robots', () => ({ knownOption: () => undefined }));
vi.mock('@/lib/appSelfUpdate', () => ({ currentAppVersion: () => '1.0.0', runAppUpdate: async () => '' }));

import { AutoUpdate } from './AutoUpdate';

describe('자동 업데이트 물음 창 — 조종 화면의 정지·E-STOP 을 덮지 않는다', () => {
  it.each(['/', '/arm', '/arm-door', '/arm-manual', '/arm-motion', '/front-foot'])('%s 에서는 미뤘다가 벗어나면 띄운다', async (path) => {
    h.path = path;
    const m = mount(AutoUpdate);
    await flush(); m.update();
    expect(m.tree).toBeNull();
    h.path = '/hub'; m.update();
    expect((m.tree as { type: unknown }).type).toBe('ConfirmModal');
    m.unmount();
  });
});

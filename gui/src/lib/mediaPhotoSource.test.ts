import { expect, it, vi } from 'vitest';
import { mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ direct: true, useRobot: (f: (s: unknown) => unknown) => f({ ip: '192.168.0.10' }), useNone: () => null,
  useRobotFile: () => ({ src: h.direct ? { uri: 'http://127.0.0.1:1/x.jpg', headers: { Authorization: 'Basic X' } } : null }) }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', Image: 'Image', ActivityIndicator: 'ActivityIndicator', Platform: { OS: 'android' }, StyleSheet: { create: (s: unknown) => s }, useWindowDimensions: h.useNone }));
vi.mock('@/theme', () => ({ useTheme: h.useNone }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/controls', () => ({ Toggle: 'Toggle', Segmented: 'Segmented' }));
vi.mock('@/components/ui/overlays', () => ({ Modal: 'Modal' }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
vi.mock('@/lib/media', () => ({ media: {}, useMedia: h.useNone }));
vi.mock('@/lib/rest', () => ({ rest: { mediaFileUrl: () => 'http://127.0.0.1:1/x.jpg' }, MEDIA_ROOT: { photo: '/api/snapshot' } }));
vi.mock('@/lib/robotFile', () => ({ useRobotFile: h.useRobotFile }));
vi.mock('@/lib/download', () => ({}));
vi.mock('@/store/mediaDownload', () => ({ useMediaDl: h.useNone, mediaDownload: {} }));
vi.mock('@/lib/ptt', () => ({ ptt: {}, usePtt: h.useNone }));
vi.mock('@/store/robot', () => ({ useRobot: h.useRobot }));
vi.mock('@/components/MediaVideo', () => ({ MediaVideo: 'MediaVideo' }));
vi.mock('@/components/ArchiveReplay', () => ({ ArchiveReplay: 'ArchiveReplay' }));
vi.mock('@/lib/pickDocument', () => ({ pickDocument: h.useNone }));
vi.mock('@/lib/sounds', () => ({ SOUNDS: [], SOUND_CATEGORIES: [] }));
vi.mock('@/components/DoneToast', () => ({ notify: h.useNone }));

import { usePhotoSource } from '@/components/panels/MediaPanel';

it('사진 소스는 배열로 준다 — 인증 헤더가 네이티브까지 간다', () => {
  expect(mount(() => usePhotoSource('a.jpg')).tree).toEqual([{ uri: 'http://127.0.0.1:1/x.jpg', headers: { Authorization: 'Basic X' } }]);
  h.direct = false;
  expect(mount(() => usePhotoSource('a.jpg')).tree).toBeNull();
});

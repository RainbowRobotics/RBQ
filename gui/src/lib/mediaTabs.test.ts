import { expect, it, vi } from 'vitest';
import { findAll, flush, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ reads: [] as string[], ip: '192.168.0.10', useRobot: (f: (s: unknown) => unknown) => f({ ip: h.ip }), useMedia: () => null }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', ScrollView: 'ScrollView', StyleSheet: { create: (s: unknown) => s } }));
vi.mock('react-native-reanimated', () => ({ default: { View: 'AnimatedView' }, FadeIn: { duration: () => undefined } }));
vi.mock('expo-router', () => ({ useLocalSearchParams: () => ({}) }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {} }) }));
vi.mock('@/components/Screen', () => ({ Screen: 'Screen' }));
vi.mock('@/components/hub/HubHeader', () => ({ HubHeader: 'HubHeader' }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/HTabs', () => ({ HTabs: 'HTabs', compactBodyStyle: {} }));
vi.mock('@/components/panels/MediaPanel', () => ({ MediaPhotos: 'P', MediaClips: 'C', MediaArchive: 'B', MediaAudio: 'A', MediaSounds: 'S', MediaShareLater: 'L' }));
vi.mock('@/store/mediaDownload', () => ({ useMediaDl: { useScreen: () => {} } }));
vi.mock('@/lib/media', () => ({ media: { refresh: async (k: string) => { h.reads.push(k); } }, useMedia: h.useMedia, groupCaptures: () => [] }));
vi.mock('@/store/robot', () => ({ useRobot: h.useRobot }));
vi.mock('@/lib/layout', () => ({ useCompactH: () => true, EDGE: 8 }));

import Media from '@/app/media';

it('들어올 때 네 목록을 한 번씩, 탭을 열면 그 목록만 다시 읽는다', async () => {
  const m = mount(Media);
  await flush(); m.update();
  expect(h.reads).toEqual(['photo', 'clip', 'archive', 'audio']);
  const open = (k: string) => { h.reads = []; (findAll(m.tree, (e) => (e.type as unknown) === 'HTabs')[0].props as { onChange: (k: string) => void }).onChange(k); m.update(); };
  open('audio'); await flush();
  expect(h.reads).toEqual(['audio']);
  open('sound'); await flush();
  expect(h.reads).toEqual(['audio']);
  open('photo'); await flush();
  expect(h.reads).toEqual(['photo']);
  m.unmount();
});

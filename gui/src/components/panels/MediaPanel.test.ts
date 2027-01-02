import { expect, it, vi } from 'vitest';
import { findAll, flush, mount, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])), color: new Proxy({}, { get: () => '#101010' }),
  fail: null as unknown,
}));
vi.mock('react-native', () => ({
  ...h.stub('View', 'Text', 'Image', 'ActivityIndicator'), StyleSheet: { create: (s: unknown) => s, absoluteFill: {} }, Platform: { OS: 'web' },
  useWindowDimensions: () => ({ width: 1280, height: 800 }),
}));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: h.color, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/ui/overlays', () => h.stub('Modal'));
vi.mock('@/components/ui/controls', () => h.stub('Toggle', 'Segmented'));
vi.mock('@/components/ui/ConfirmModal', () => h.stub('ConfirmModal'));
vi.mock('@/components/MediaVideo', () => h.stub('MediaVideo'));
vi.mock('@/components/ArchiveReplay', () => h.stub('ArchiveReplay'));
vi.mock('@/components/DoneToast', () => h.stub('notify'));
vi.mock('@/lib/robotFile', () => h.stub('useRobotFile'));
vi.mock('@/lib/download', () => h.stub('saveMediaFile', 'shareSaved'));
vi.mock('@/lib/pickDocument', () => h.stub('pickDocument'));
vi.mock('@/lib/sounds', () => ({ SOUNDS: [], SOUND_CATEGORIES: [] }));
vi.mock('@/lib/rest', () => ({ rest: {}, MEDIA_ROOT: {} }));
vi.mock('@/lib/ptt', () => ({ ptt: { refreshStatus() {} }, usePtt: (f: (s: unknown) => unknown) => f({ status: null }) }));
vi.mock('@/store/mediaDownload', () => h.stub('useMediaDl', 'mediaDownload'));
vi.mock('@/store/robot', () => ({ useRobot: (f: (s: unknown) => unknown) => f({ ip: 'robot' }) }));
vi.mock('@/lib/media', () => ({
  media: { startRecord: async () => { throw h.fail; } }, humanSize: String,
  useMedia: (f: (s: unknown) => unknown) => f({ recordingPath: null, recordingSource: 'mic', recordingSince: 0, lastRecQuiet: null }),
}));
vi.mock('@/lib/robotMedia.web', () => ({ mediaTicket: async () => null, fetchRobotMedia: async () => { throw h.fail; } }));

import { commandRefused } from '@/lib/commandBus';
import { RemoteUnsupportedError } from '@/lib/robotTunnel';
import { DownloadStatusError } from '@/lib/fetchResuming';
import { MediaVideo } from '@/components/MediaVideo.web';
import { RecordControl } from './MediaPanel';

it.each([
  ['audio not ready', 503, '로봇 프로그램이 아직 준비되지 않았습니다 — 잠시 뒤 다시 하세요'],
  ['no microphone', 400, '로봇에 마이크가 없습니다'],
])('녹음 단추 — 로봇이 거절하면(%s) 까닭만 적는다', async (error, status, want) => {
  h.fail = commandRefused('/api/audio/record', status, { error });
  const m = mount(() => RecordControl({}));
  await findAll(m.tree, (e) => e.props.accessibilityLabel === '녹음 시작')[0].props.onPress();
  m.update();
  m.unmount();
  expect(text(m.tree)).toContain(want);
  expect(text(m.tree)).not.toMatch(/\/api|status/);
});

it.each([
  ['원격을 모르는 옛 로봇', new RemoteUnsupportedError('/api/blackbox_video/file?path=a.mp4'), '이 로봇 소프트웨어는 원격에서 이 기능을 지원하지 않습니다'],
  ['지워진 영상', new DownloadStatusError(404), '로봇이 처리하지 못했습니다 (HTTP 404)'],
])('보관함 영상 재생 — %s', async (_, fail, want) => {
  h.fail = fail;
  const m = mount(() => MediaVideo({ kind: 'archive', path: 'a.mp4', size: 1 }));
  await flush();
  m.update();
  m.unmount();
  expect(text(m.tree)).toContain(`영상을 가져오지 못했습니다 — ${want}`);
  expect(text(m.tree)).not.toContain('/api');
});

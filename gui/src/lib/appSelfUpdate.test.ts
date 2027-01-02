import { beforeEach, describe, expect, it, vi } from 'vitest';
vi.mock('react-native', () => ({ Linking: {}, Platform: { OS: 'web' } }));
vi.mock('expo-constants', () => ({ default: { expoConfig: {} } }));
vi.mock('expo-file-system/legacy', () => ({ cacheDirectory: '', getContentUriAsync: vi.fn() }));
vi.mock('expo-intent-launcher', () => ({}));
vi.mock('@/lib/fileDownload', () => ({ downloadToFile: vi.fn() }));
vi.mock('@/lib/desktopBridge', () => ({ isDesktop: () => true }));
vi.mock('@/lib/firmwareRelease', () => ({ CHANNEL: 'release', cmpBase: vi.fn() }));
const live = vi.hoisted(() => ({ robot: { isStanding: false } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ conn: 'connected' }) } }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: { getState: () => live } }));
import { runAppUpdate } from './appSelfUpdate';

const REL = { tag: 'v1', version: '1', channel: 'release' as const };
let calls: string[] = [];
let onDownload = () => {};
let body = '\nOK';
beforeEach(() => {
  calls = []; onDownload = () => {}; body = '\nOK'; live.robot.isStanding = false;
  vi.stubGlobal('fetch', async (u: string) => {
    calls.push(u);
    if (u.includes('run=1')) return new Response(null, { status: 204 });
    onDownload();
    return new Response(body);
  });
});

describe('윈도우 앱 업데이트 — 설치기가 앱을 닫기 직전에 로봇이 서 있는지 본다', () => {
  it('앉아 있으면 다 받은 뒤 설치기를 실행한다', async () => {
    await expect(runAppUpdate(REL, 'exe')).resolves.toContain('설치 중');
    expect(calls).toEqual(['/app-update?channel=release&tag=v1', '/app-update?run=1']);
  });

  it('받는 사이 로봇을 세웠으면 설치기를 실행하지 않고 알린다', async () => {
    onDownload = () => { live.robot.isStanding = true; };
    await expect(runAppUpdate(REL, 'exe')).rejects.toThrow('서 있습니다');
    expect(calls).toHaveLength(1);
  });

  it('받기가 실패하면 실행하지 않는다', async () => {
    body = '\nERR:체크섬 불일치';
    await expect(runAppUpdate(REL, 'exe')).rejects.toThrow('체크섬');
    expect(calls).toHaveLength(1);
  });

  it('AppImage 는 프록시가 교체까지 한다 — 실행 요청이 없다', async () => {
    await expect(runAppUpdate(REL, 'appimage')).resolves.toContain('교체 완료');
    expect(calls).toHaveLength(1);
  });
});

import { describe, expect, it, vi } from 'vitest';
import { findAll, flush, mount } from '@/testing/miniReact';

vi.mock('react-native', () => ({ View: 'View', Text: 'Text', Pressable: 'Pressable', StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/overlays', () => ({ Popover: 'Popover' }));
vi.mock('@/lib/media', () => ({ media: {}, useMedia: () => null, mmss: String }));
vi.mock('@/store/ptzState', () => ({ ptzOriginalShot: () => false }));
vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: { hasMic: false } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ audio: {}, setAudio: () => {} }) } }));

import { commandRefused, setStreamerCommandSender } from '@/lib/commandBus';
import { applyAudioReadback, usePtt } from '@/lib/ptt';
import { useTelemetry } from '@/store/telemetry';
import { PttButton } from './ToolDock';

const locked = (amp: boolean | undefined, output?: 'robot' | 'ptz') => {
  useTelemetry.setState({ pdu: amp === undefined ? undefined : ({ amp } as never) });
  usePtt.setState({ status: null });
  if (output) applyAudioReadback({ output });
  const b = findAll(mount(() => PttButton({ right: 0, bottom: 0 })).tree, (e) => e.props.accessibilityLabel === '워키토키')[0].props;
  const dim = b.style.some((s: { opacity?: number }) => s && typeof s === 'object' && s.opacity != null && s.opacity < 1);
  expect(dim).toBe(!!b.disabled);
  return !!b.disabled;
};

describe('워키토키 버튼 — 말해도 소리가 안 나는 때만 잠근다', () => {
  it('로봇 스피커로 나가는데 앰프가 꺼져 있으면 잠근다', () => {
    expect(locked(false, 'robot')).toBe(true);
    expect(locked(true, 'robot')).toBe(false);
  });

  it('PTZ 스피커로 나가면 로봇 앰프가 꺼져 있어도 누를 수 있다 — PTZ 는 자체 앰프다', () => {
    expect(locked(false, 'ptz')).toBe(false);
  });

  it('어디로 나가는지 모르는 옛 로봇은 앰프만 본다, 전원 상태를 아직 못 받았으면 잠그지 않는다', () => {
    expect(locked(false)).toBe(true);
    expect(locked(undefined)).toBe(false);
  });

  it('PTZ 로봇을 쓰다 장치 상태를 모르는 옛 로봇으로 바꾸면 앞 로봇의 출력이 남지 않는다', async () => {
    setStreamerCommandSender(async () => ({ audio: { output: 'ptz' } }));
    await flush();
    expect(usePtt.getState().status?.output).toBe('ptz');
    setStreamerCommandSender(async (_m, path) => { throw commandRefused(path, 404, { error: 'unknown command route' }); });
    await flush();
    expect(usePtt.getState().status).toBeNull();
  });

  it('같은 로봇이 잠깐 답을 못 하면 알던 상태를 그대로 둔다', async () => {
    setStreamerCommandSender(async () => ({ audio: { output: 'ptz' } }));
    await flush();
    setStreamerCommandSender(async (path) => { throw new Error(`${path} — 스트리머 command 응답 없음(8s)`); });
    await flush();
    expect(usePtt.getState().status?.output).toBe('ptz');
  });
});

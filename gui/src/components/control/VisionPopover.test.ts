import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, flush, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  stealth: vi.fn(async (_ip: string, _v: boolean) => {}), p2g: vi.fn(async (_ip: string, _v: boolean) => {}),
  put: vi.fn(async () => {}), told: [] as unknown[],
}));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', Platform: { OS: 'web' }, StyleSheet: { create: (s: unknown) => s }, useWindowDimensions: () => ({ height: 800 }) }));
vi.mock('react-native-safe-area-context', () => ({ useSafeAreaInsets: () => ({ right: 0 }) }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {} }) }));
vi.mock('@/components/ui/overlays', () => ({ Popover: 'Popover' }));
vi.mock('@/components/ui/controls', () => ({ Toggle: 'Toggle', Segmented: 'Segmented' }));
vi.mock('@/components/control/ToolRail', () => ({ railAnchor: () => ({}) }));
vi.mock('@/store/ptzState', () => ({ usePtzStatePoll: () => {}, usePtzView: () => ({}) }));
vi.mock('@/lib/ptzPanel', () => ({ dayNightKey: () => '' }));
vi.mock('@/lib/rest', async () => ({ 
  actions: { visionPoint2Go: h.p2g, visionFaceDetect: h.put, visionDockScan: h.put, irProjector: h.put, visionWebrtcResolution: h.put },
  VISION_PROGRAM: { FaceDetection: 11 },
  restErrorText: (await vi.importActual<typeof import('@/lib/errorText')>('@/lib/errorText')).restErrorText, WEBRTC_RES: [{ width: 1280, height: 720 }, { width: 960, height: 540 }],
}));
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.told.push(a); } }));
vi.mock('@/lib/vision', () => ({ setNightMode: h.put }));
vi.mock('@/lib/stealth', () => ({ setStealthMode: h.stealth }));
vi.mock('@/store/robots', async () => ({ SIM_SERIAL: 'sim', useRobots: (await import('zustand')).create(() => ({ currentSerial: 'A' as string | null })) }));

import type { PduState } from '@/lib/robotState';
import { useFeatures } from '@/store/capability';
import { useRobot } from '@/store/robot';
import { useRobots } from '@/store/robots';
import { useTelemetry } from '@/store/telemetry';
import { useViewport } from '@/store/viewport';
import { useVisionToggles } from '@/store/visionToggles';
import { VisionPopover } from './VisionPopover';

const row = (nm: string) => findAll(mount(() => VisionPopover({ onClose: () => {} })).tree, (e) => e.props.nm === nm)[0].props;
const stealthRow = (features: { can_fd: boolean } | null) => {
  useFeatures.setState({ features: features as never });
  return row('스텔스');
};

describe('비전 팝오버 — 스텔스', () => {
  beforeEach(() => { h.stealth.mockClear(); useVisionToggles.setState({ stealth: false }); useTelemetry.setState({ pdu: undefined }); });

  it('CAN FD 로봇이면 잠그고 까닭을 보인다 — 전에 켠 것이 기억돼 있어도 꺼짐으로', () => {
    useVisionToggles.setState({ stealth: true });
    expect(stealthRow({ can_fd: true })).toMatchObject({ disabled: true, on: false, sub: 'CAN FD 로봇에서는 쓸 수 없습니다' });
  });

  it('★옛 전원 보드면 잠그고 까닭을 보인다 — 그 보드에서 0x20 은 IMU 리셋이라 서 있는 로봇이 넘어질 수 있다', () => {
    useVisionToggles.setState({ stealth: true });
    useTelemetry.setState({ pdu: { id: 0 } as PduState });
    expect(stealthRow({ can_fd: false })).toMatchObject({ disabled: true, on: false, sub: '이 로봇의 전원 보드에서는 쓸 수 없습니다' });
    useTelemetry.setState({ pdu: { id: 1 } as PduState });
    expect(stealthRow({ can_fd: false })).toMatchObject({ disabled: false, on: true });
  });

  it.each([['그 밖의 로봇', { can_fd: false }], ['종류를 안 알려 주는 옛 로봇', null]])('%s은 그대로 켜고 끈다', (_n, features) => {
    const r = stealthRow(features);
    expect([!!r.disabled, r.on, r.sub]).toEqual([false, false, 'LED·표시등 소등']);
    r.onChange(true);
    expect(h.stealth.mock.calls[0][1]).toBe(true);
    expect(stealthRow(features).on).toBe(true);
  });
});

describe('비전 팝오버 — Point to Go 는 로봇을 따라가지 않는다', () => {
  const on = () => useViewport.getState().p2g;
  const pick = (serial: string) => useRobots.setState({ currentSerial: serial });
  beforeEach(() => {
    h.p2g.mockReset().mockResolvedValue(undefined);
    pick('A');
    useRobot.setState({ ip: '192.168.0.10' });
    useViewport.setState({ key: 'front', p2g: false });
    row('Point to Go').onChange(true);
    expect(on()).toBe(true);
  });

  it('사람을 따라가는 동안은 잠그고 까닭을 보인다 — 로봇이 받지 않는다. 추종 상태를 안 보내는 옛 로봇은 전처럼', () => {
    const now = (followingRunning: boolean | undefined) => {
      useTelemetry.setState({ robot: { followingRunning } as never });
      const r = row('Point to Go');
      return [!!r.disabled, r.sub];
    };
    expect(now(true)).toEqual([true, '사람 추종 중에는 쓸 수 없습니다']);
    expect(now(false)).toEqual([false, '전방 영상의 바닥을 탭한 지점으로 이동']);
    expect(now(undefined)).toEqual([false, '전방 영상의 바닥을 탭한 지점으로 이동']);
  });

  it('★다른 로봇을 고르면 꺼진다 — 로봇망 주소는 모두 같다', () => {
    pick('B');
    expect(on()).toBe(false);
    expect(row('Point to Go').on).toBe(false);
  });

  it('고른 로봇은 그대로인데 다른 주소에 붙으면 꺼진다', () => {
    useRobot.setState({ ip: 'RBQ105' });
    expect(on()).toBe(false);
  });

  it('같은 로봇에 다시 붙거나 앱 내 시뮬에 다녀오면 켜 둔 대로다', () => {
    useRobot.setState({ conn: 'disconnected' });
    useRobot.setState({ conn: 'connected' });
    pick('sim'); pick('A');
    expect(on()).toBe(true);
  });

  it('끄기가 실패해 되돌릴 때 이미 다른 로봇이면 켜지 않는다', async () => {
    let fail!: (e: Error) => void;
    h.p2g.mockReturnValueOnce(new Promise((_, rej) => { fail = rej; }));
    row('Point to Go').onChange(false);
    pick('B');
    fail(new Error('연결이 끊겼습니다'));
    await flush();
    expect(on()).toBe(false);
  });

  it('같은 로봇에서 끄기가 실패하면 종전대로 켜짐으로 되돌린다 — 로봇은 아직 켜져 있다', async () => {
    h.p2g.mockRejectedValueOnce(new Error('timeout'));
    row('Point to Go').onChange(false);
    await flush();
    expect(on()).toBe(true);
  });
});

describe('비전 팝오버 — 로봇이 받지 않으면 까닭을 알린다', () => {
  const WHY = '/api/vision/x → command status 503 (vision ipc not ready)', SAID = '로봇 프로그램이 아직 준비되지 않았습니다 — 잠시 뒤 다시 하세요';
  const resolution = () => findAll(mount(() => VisionPopover({ onClose: () => {} })).tree, (e) => (e.type as unknown) === 'Segmented')[0].props;
  const PLACES: [string, () => { value: unknown; flip: () => void }][] = [
    ...['야간 모드', '스텔스', 'FACE', 'DOCK 스캔', 'IR 프로젝터'].map((nm): [string, () => { value: unknown; flip: () => void }] =>
      [nm, () => { const p = row(nm); return { value: p.on, flip: () => p.onChange(!p.on) }; }]),
    ['영상 해상도', () => { const p = resolution(); return { value: p.value, flip: () => p.onChange('1') }; }],
  ];
  beforeEach(() => {
    h.told = [];
    h.put.mockReset().mockResolvedValue(undefined);
    h.stealth.mockReset().mockResolvedValue(undefined);
    useFeatures.setState({ features: { can_fd: false } as never });
    useTelemetry.setState({ pdu: undefined, sensors: [{ projector: true }] as never });
    useVisionToggles.setState({ night: false, stealth: false, faceDetect: false, dockScan: true, irProjector: false, resIdx: 0, err: '' });
  });

  it.each(PLACES)('%s', async (nm, look) => {
    const before = look().value;
    h.put.mockRejectedValue(new Error(WHY));
    h.stealth.mockRejectedValue(new Error(WHY));
    look().flip();
    await flush();
    expect(h.told).toEqual([[`${nm} — ${SAID}`, 'warn']]);
    expect(look().value).toBe(before);
    expect(useVisionToggles.getState().err).toBe('');
  });

  it.each(PLACES)('%s — 받으면 조용히 바뀐다', async (_nm, look) => {
    const before = look().value;
    look().flip();
    await flush();
    expect(h.told).toEqual([]);
    expect(look().value).not.toBe(before);
  });

  it('카메라 점검 화면에서 누른 IR 프로젝터의 까닭은 그 화면 글(err)로 남고 알림은 없다', async () => {
    h.put.mockRejectedValue(new Error(WHY));
    useVisionToggles.getState().toProjector('A', true);
    await flush();
    expect([useVisionToggles.getState().err, h.told]).toEqual([SAID, []]);
  });
});

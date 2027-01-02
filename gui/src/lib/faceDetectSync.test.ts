import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({ face: vi.fn(async (_ip: string, _v: boolean): Promise<{ program?: number }> => ({})) }));
vi.mock('react-native', () => ({}));
vi.mock('@/lib/rest', async () => ({
  actions: { visionFaceDetect: h.face }, VISION_PROGRAM: { FaceDetection: 11 },
  WEBRTC_RES: [],
  restErrorText: (await vi.importActual<typeof import('@/lib/errorText')>('@/lib/errorText')).restErrorText,
}));
vi.mock('@/lib/vision', () => ({}));
vi.mock('@/lib/stealth', () => ({}));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ setObsAvoidEnabled: () => {}, setVisionWalkEnabled: () => {} }) } }));
vi.mock('@/store/capability', () => ({ heightAdjustNow: () => false, useFeatures: { subscribe: () => () => {} } }));
vi.mock('@/lib/fileKv', () => ({ fileBackedStorage: { getItem: () => null, setItem: () => {}, removeItem: () => {} } }));
vi.mock('@/lib/commandBus', () => ({ onStreamerCommandReady: () => () => {} }));
vi.mock('@/store/robots', async () => ({ SIM_SERIAL: 'sim', useRobots: (await import('zustand')).create(() => ({ currentSerial: 'A' })) }));

import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';
import { FACE_PENDING_MS, useVisionToggles } from '@/store/visionToggles';
import { installRobotSettingsSync } from './robotSettingsSync';
import { useRobotSettings } from '@/store/robotSettings';

describe('FACE 스위치 — 로봇의 실제 상태', () => {
  installRobotSettingsSync();
  const report = (running: boolean) => useTelemetry.setState({ visionPrograms: Array.from({ length: 25 }, (_, i) => ({ running: i === 11 && running })) as never });
  const on = () => useVisionToggles.getState().faceDetect;

  beforeEach(() => { vi.useFakeTimers(); h.face.mockReset(); h.face.mockResolvedValue({ program: 11 });
    useRobot.setState({ ip: 'robot' }); useTelemetry.setState({ visionPrograms: undefined });
    useVisionToggles.setState({ faceDetect: false, faceReported: false, facePendingUntil: 0, err: '' }); });
  afterEach(() => { vi.useRealTimers(); });

  it('로봇이 받지 않으면 되돌아가고 까닭을 돌려준다', async () => {
    h.face.mockRejectedValue(new Error('no'));
    expect(await useVisionToggles.getState().toFace('robot', true)).not.toBe('');
    expect(on()).toBe(false);
  });

  it('다른 기기에서 켠 것도 켜짐으로 보이고, 로봇이 재부팅하면 꺼짐이 된다', () => {
    report(true); expect(on()).toBe(true);
    report(false); expect(on()).toBe(false);
  });

  it('누른 직후 옛 상태로 되돌아가지 않고, 뜨지 못하면 꺼짐으로 돌아온다', async () => {
    await useVisionToggles.getState().toFace('robot', true);
    report(false); expect(on()).toBe(true);
    vi.advanceTimersByTime(FACE_PENDING_MS); report(false); expect(on()).toBe(false);
  });

  it('켜진 뒤 앱이 죽으면 기다리지 않고 꺼짐이 된다', async () => {
    await useVisionToggles.getState().toFace('robot', true);
    report(true); report(false); expect(on()).toBe(false);
  });

  it('상태를 알려 주지 않는 옛 로봇은 보낸 값을 그대로 보인다', async () => {
    h.face.mockResolvedValue({});
    await useVisionToggles.getState().toFace('robot', true);
    vi.advanceTimersByTime(FACE_PENDING_MS * 2); report(false); expect(on()).toBe(true);
  });

  it('다른 로봇으로 바꾸면 꺼짐에서 시작한다', () => {
    useRobotSettings.getState().setSerial('A');
    report(true); expect(on()).toBe(true);
    useRobotSettings.getState().setSerial('B');
    expect(on()).toBe(false);
  });
});

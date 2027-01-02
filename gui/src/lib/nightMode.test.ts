import { beforeEach, describe, expect, it, vi } from 'vitest';
import { flush } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ told: [] as unknown[], sent: [] as string[] }));
vi.mock('react-native', () => ({ Platform: { OS: 'android' } }));
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.told.push(a); } }));
vi.mock('./commandBus', async (original) => ({
  ...await original<object>(),
  dcCommand: async (_method: string, path: string) => { h.sent.push(path); throw Object.assign(new Error(`${path} → 403 (not owner)`), { status: 403 }); },
  streamerCommand: async () => ({}),
}));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/lib/webrtcClient', () => ({ webrtcClient: {} }));
vi.mock('@/lib/robotTlsPlatform', () => ({}));

import { useTelemetry } from '@/store/telemetry';
import { setNightMode } from './vision';

const CCTV = Object.assign([], { 34: { connected: true } }) as never;
const robot = (devices: never | undefined, irled: boolean) => useTelemetry.setState({ devices, pdu: { irled } as never });
const cctv = ['야간 모드 · CCTV — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요', 'warn'];
const led = ['야간 모드 · IR LED — 제어권이 없습니다 — 상단바에서 제어권을 가져오세요', 'warn'];

describe('야간 모드 — 로봇이 CCTV·IR LED 명령을 받지 않으면', () => {
  beforeEach(() => { h.told = []; h.sent = []; vi.spyOn(console, 'warn').mockImplementation(() => {}); });

  it.each<[string, boolean, never | undefined, boolean, string[][]]>([
    ['CCTV 로봇에서 켤 때', true, CCTV, false, [cctv]],
    ['CCTV 로봇에서 끌 때', false, CCTV, false, [cctv]],
    ['IR LED 가 켜진 채 끌 때', false, undefined, true, [led]],
    ['둘 다 없는 로봇', false, undefined, false, []],
  ])('%s', async (_, night, devices, irled, want) => {
    robot(devices, irled);
    await setNightMode('robot', night);
    await flush();
    expect(h.sent).toEqual(night ? ['/api/motion/command'] : ['/api/motion/command', '/api/pdu/power']);
    expect(h.told).toEqual(want);
  });
});

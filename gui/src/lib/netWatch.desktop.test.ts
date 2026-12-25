import { afterEach, beforeEach, expect, it, vi } from 'vitest';
const m = vi.hoisted(() => ({ ip: '', id: '', reconnect: vi.fn() }));
vi.mock('react-native', () => ({ Platform: { OS: 'web' } }));
vi.mock('@react-native-community/netinfo', () => ({ default: {} }));
vi.mock('./desktopBridge', () => ({ isDesktop: () => true }));
vi.mock('./connectNow', () => ({ reconnectCurrent: m.reconnect }));
vi.mock('./demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/store/wifi', () => ({ useWifi: { getState: () => ({ refreshCurrent: async () => {} }) } }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: m.ip }) } }));
import { installNetWatch } from './netWatch';

const WLAN = 'wlan0:192.168.0.11/255.255.255.0';
const LO = 'enp4s0:10.20.30.134/255.255.255.0';
const tick = () => vi.advanceTimersByTimeAsync(2000);
let stop = () => {};
beforeEach(async () => {
  vi.useFakeTimers();
  vi.stubGlobal('fetch', async () => ({ ok: true, json: async () => ({ id: m.id }) }));
  vi.spyOn(console, 'log').mockImplementation(() => {});
  Object.assign(m, { ip: '127.0.0.1', id: `${LO},${WLAN}` });
  stop = installNetWatch();
  await tick();
  m.reconnect.mockClear();
});
afterEach(() => { stop(); vi.useRealTimers(); vi.unstubAllGlobals(); });

it('로봇 주소만 바꾸면(시뮬 → 로봇) 방금 붙은 연결을 끊지 않는다', async () => {
  m.ip = '192.168.0.10';
  await tick(); await tick();
  expect(m.reconnect).not.toHaveBeenCalled();
});

it('주소를 바꾼 뒤에도 기기가 로봇 망을 벗어났다 돌아오면 다시 붙는다', async () => {
  m.ip = '192.168.0.10';
  await tick();
  m.id = LO; await tick();
  expect(m.reconnect).toHaveBeenCalledTimes(1);
  m.id = `${LO},${WLAN}`; await tick();
  expect(m.reconnect).toHaveBeenCalledTimes(2);
});

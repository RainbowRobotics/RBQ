import { describe, it, expect, beforeEach, vi } from 'vitest';

const w = vi.hoisted(() => {
  process.env.EXPO_PUBLIC_ROBOT_DEFAULT_AUTH = 'common';
  type Bot = { serial: string; pw: string; plain?: boolean };
  return { at: null as Bot | null, prompts: [] as string[], attempt: () => {} };
});
vi.mock('@/lib/connectNow', () => ({
  connectNow: vi.fn(() => w.attempt()), reconnectCurrent: vi.fn(() => { w.attempt(); return true; }),
  disconnectAll: vi.fn(), resumeCurrent: vi.fn(), userDisconnected: () => false, currentTarget: vi.fn(() => ({ route: 'direct', addr: '192.168.0.10' })),
}));
vi.mock('@/lib/robotScan', () => ({ probeLan: vi.fn(), ROBOT_LAN_IP: '192.168.0.10' }));
vi.mock('@/lib/rest', () => ({ rest: { serialNumber: vi.fn(), version: vi.fn(async () => ({})) } }));
vi.mock('@/lib/firmwareRelease', () => ({ LEGACY_SYSTEM: 'legacy' }));
vi.mock('@/lib/ota', () => ({ otaProbe: vi.fn(async () => null), visionOtaIp: () => '192.168.0.12' }));
vi.mock('../../modules/robot-tls/src/RobotTlsModule', () => ({ default: { probe: vi.fn(), relay: vi.fn(), close: vi.fn() } }));
vi.mock('@/store/settings', () => ({ useSettings: { getState: () => ({ robotVersion: 'none', setRobotVersion: () => {}, otaSystems: {}, rememberOtaSystem: () => {} }) } }));
vi.mock('@/lib/robotWifi', () => ({ switchToRobotWifi: vi.fn(async () => 'unsupported'), pinRobotWifi: vi.fn() }));
vi.mock('@/lib/desktopBridge', () => ({ isDesktop: () => false, wifiCurrent: vi.fn(async () => null), wifiScan: vi.fn(async () => []), wifiConnect: vi.fn() }));
vi.mock('@/lib/currentSsid', () => ({ currentSsid: vi.fn(async () => (w.at ? `AP_${w.at.serial || 'X'}` : null)) }));
vi.mock('@/lib/robotLink', () => ({ robotLink: vi.fn(async () => 'wifi') }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, getDemoBaseRobot: () => null, getDemoBaseLevel: () => null }));
vi.mock('@react-native-async-storage/async-storage', () => ({
  default: { getItem: vi.fn(async () => null), setItem: vi.fn(async () => {}), removeItem: vi.fn(async () => {}) },
}));

import { probeLan } from '@/lib/robotScan';
import { robotAuth, reportAuthFailure, authFailure, ipKey } from '@/lib/auth';
import { robotGuard } from '@/lib/robotGuard';
import { useRobot } from '@/store/robot';
import { useRobots, passwordKeyFor, type RobotProfile } from './robots';

const IP = '192.168.0.10';
const basic = (pw: string) => `Basic ${btoa(`rbq:${pw}`)}`;
const profile = (serial: string): RobotProfile => ({ serial, name: serial, lan: { ip: IP }, lastVia: 'lan', lastSeenAt: 1 });
const N = { serial: 'RBQ10-001', pw: 'common' }, M = { serial: 'RBQ10-002', pw: 'common' };
const OWN = { serial: 'RBQ10-009', pw: 'own-password' };
const OLD = { serial: 'RBQ10-005', pw: 'common', plain: true };
const flush = async () => { for (let i = 0; i < 40; i++) await Promise.resolve(); };

w.attempt = () => {
  const bot = w.at, sent = robotAuth();
  void (async () => {
    await Promise.resolve();
    if (!bot || bot !== w.at) return;
    if (sent.Authorization !== basic(bot.pw)) {
      reportAuthFailure(undefined, false, sent);
      useRobot.setState({ conn: 'disconnected' });
      return;
    }
    useRobot.setState({ conn: 'connected' });
    const want = robotGuard().expected();
    if (want && bot.serial && bot.serial !== want) { useRobot.setState({ conn: 'disconnected' }); robotGuard().mismatch(bot.serial); }
  })();
};

async function hopTo(bot: typeof w.at) {
  w.at = bot;
  useRobot.setState({ conn: 'connecting' });
  w.attempt();
  for (let i = 0; i < 6; i++) {
    await flush();
    if (useRobot.getState().authNeeded) {
      w.prompts.push(bot!.serial);
      const { target, probe } = authFailure();
      useRobots.getState().setPassword(passwordKeyFor(target, probe)!, bot!.pw);
      useRobot.setState({ connError: null, authNeeded: false });
      if (!probe) w.attempt();
    } else if (useRobots.getState().lanOffer) await useRobots.getState().acceptLanOffer();
  }
}

beforeEach(() => {
  w.at = null; w.prompts = [];
  vi.mocked(probeLan).mockImplementation(async (ip: string) => {
    if (!w.at) return null;
    if (w.at.plain) {
      const h = robotAuth(ip);
      if (h.Authorization !== basic(w.at.pw)) { reportAuthFailure(ip, true, h); return null; }
    }
    return w.at.serial;
  });
  useRobots.setState({ local: [N, M, OWN, OLD].map((b) => profile(b.serial)), currentSerial: N.serial, passwords: {}, lanOffer: null, lanOfferDismissed: null });
  useRobot.setState({ ip: IP, conn: 'disconnected', authNeeded: false, connError: null });
});

describe('로봇을 옮겨 다녀도 비밀번호 창은 비밀번호를 따로 정한 로봇에서만', () => {
  it('창은 따로 정한 로봇에서 처음 한 번, 그 로봇 칸에만 저장', async () => {
    for (const bot of [N, OWN, N, M, OWN, N]) {
      await hopTo(bot);
      expect(useRobot.getState().conn).toBe('connected');
      expect(useRobots.getState().currentSerial).toBe(bot.serial);
      expect(useRobot.getState().connError).toBeNull();
    }
    expect(w.prompts).toEqual([OWN.serial]);
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: OWN.pw });
  });
  it('따로 정한 로봇에서 HTTPS 전 로봇으로 옮겨도 창이 안 뜬다 — 시리얼을 물을 때 그 비밀번호를 보내지 않는다', async () => {
    useRobots.setState({ currentSerial: OWN.serial, passwords: { [OWN.serial]: OWN.pw } });
    await hopTo(OLD);
    expect(w.prompts).toEqual([]);
    expect(useRobots.getState().currentSerial).toBe(OLD.serial);
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: OWN.pw });
  });
  it('옛 판이 일반 로봇에 잘못 저장해 둔 비밀번호는 창 없이 지우고 공통 비밀번호로 붙는다', async () => {
    useRobots.setState({ passwords: { [N.serial]: OWN.pw } });
    await hopTo(N);
    expect(w.prompts).toEqual([]);
    expect(useRobot.getState().conn).toBe('connected');
    expect(useRobots.getState().passwords).toEqual({});
  });
  it('주소 칸(ip:)에 잘못 남은 비밀번호도 창 없이 지운다', async () => {
    useRobots.setState({ currentSerial: OLD.serial, passwords: { [ipKey(IP)]: OWN.pw } });
    w.at = OLD;
    expect(await probeLan(IP)).toBeNull();
    await flush();
    expect(useRobot.getState().authNeeded).toBe(false);
    expect(await probeLan(IP)).toBe(OLD.serial);
  });
  it('[연결] 을 누르기 전에 떠난 로봇 찾기가 누른 뒤에 끝나도 띠를 되살리지 않는다', async () => {
    const answers: (() => void)[] = [];
    const slow = () => new Promise<string>((r) => { answers.push(() => r(M.serial)); });
    vi.mocked(probeLan).mockImplementationOnce(slow).mockImplementationOnce(slow);
    w.at = M;
    const early = useRobots.getState().offerLanRobot();
    useRobots.setState({ lanOffer: { key: M.serial, serial: M.serial, name: M.serial } });
    const pressed = useRobots.getState().acceptLanOffer();
    answers[0](); await early;
    expect(useRobots.getState().lanOffer).toBeNull();
    answers[1](); await pressed; await flush();
    expect(useRobots.getState().currentSerial).toBe(M.serial);
    expect(useRobot.getState().conn).toBe('connected');
  });
  it('와이파이가 느려 어느 로봇인지 못 물었으면 저장된 비밀번호를 지우지 않고 다시 묻는다', async () => {
    useRobots.setState({ currentSerial: OWN.serial, passwords: { [OWN.serial]: OWN.pw } });
    vi.mocked(probeLan).mockResolvedValueOnce(null).mockResolvedValueOnce(null);
    await hopTo(N);
    expect(w.prompts).toEqual([]);
    expect(useRobots.getState().currentSerial).toBe(N.serial);
    expect(useRobot.getState().conn).toBe('connected');
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: OWN.pw });
  });
  it('못 물은 채 창을 띄워 직전 로봇 칸에 저장하지 않는다', async () => {
    vi.mocked(probeLan).mockResolvedValueOnce(null).mockResolvedValueOnce(null);
    await hopTo(OWN);
    expect(w.prompts).toEqual([OWN.serial]);
    expect(useRobots.getState().currentSerial).toBe(OWN.serial);
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: OWN.pw });
  });
  it('시리얼을 끝내 안 주는 로봇이면 묻는다 — 저장된 값은 그대로 둔다', async () => {
    useRobots.setState({ currentSerial: OWN.serial, passwords: { [OWN.serial]: 'before' } });
    vi.mocked(probeLan).mockResolvedValue(null);
    w.at = OWN; w.attempt();
    await flush(); await flush();
    expect(useRobot.getState().authNeeded).toBe(true);
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: 'before' });
  });
  it('못 물은 횟수는 로봇을 확인하면 다시 센다 — 옮길 때마다 쌓여 창이 뜨지 않게', async () => {
    useRobots.setState({ currentSerial: OWN.serial, passwords: { [OWN.serial]: OWN.pw } });
    for (const bot of [N, OWN, M, OWN]) {
      vi.mocked(probeLan).mockResolvedValueOnce(null).mockResolvedValueOnce(null);
      await hopTo(bot);
      expect(useRobots.getState().currentSerial).toBe(bot.serial);
    }
    expect(w.prompts).toEqual([]);
  });
  it('못 물은 채 원래 로봇으로 돌아와 붙어도 다시 센다', async () => {
    for (let i = 0; i < 5; i++) {
      vi.mocked(probeLan).mockImplementationOnce(async () => { w.at = N; return null; });
      await hopTo(OWN);
      expect(useRobot.getState().conn).toBe('connected');
    }
    expect(w.prompts).toEqual([]);
    expect(useRobots.getState().passwords).toEqual({});
  });
  it('비밀번호가 틀렸다는 알림은 창과 함께만 — 와이파이만 옮긴 로봇, 고쳐 붙는 로봇에서는 스치지도 않는다', async () => {
    const seen: string[] = [];
    const off = useRobot.subscribe((s) => { if (s.connError) seen.push(`${w.at!.serial} ${s.authNeeded || s.connError}`); });
    w.at = OWN;
    w.attempt(); await flush();
    useRobots.setState({ currentSerial: M.serial, passwords: { [M.serial]: 'stale' } });
    w.at = M; w.attempt(); await flush();
    expect(seen).toEqual([]);
    useRobots.setState({ currentSerial: OWN.serial });
    w.at = OWN; w.attempt(); await flush();
    off();
    expect(useRobot.getState().authNeeded).toBe(true);
    expect(useRobot.getState().connError).toMatch(/비밀번호가 맞지 않습니다/);
  });
  it('공유기 밑 주소를 다른 로봇이 물려받았으면 창 대신 까닭을 남긴다 — 띠는 로봇망(.10)만 본다', async () => {
    const ip = '10.0.0.7';
    useRobots.setState({ local: [{ ...profile(OWN.serial), lan: { ip } }], currentSerial: OWN.serial, passwords: { [OWN.serial]: OWN.pw } });
    useRobot.setState({ ip });
    vi.mocked(probeLan).mockImplementation(async (a) => (a === ip ? N.serial : null));
    w.at = N; w.attempt();
    await flush();
    expect(useRobot.getState().authNeeded).toBe(false);
    expect(useRobot.getState().connError).toMatch(/다른 로봇/);
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: OWN.pw });
  });
  it('창이 떠 있는 동안 그 로봇의 [연결] 띠는 없다 — 허브의 3 초 재시도가 되살리지 않고, 창보다 먼저 뜬 띠는 걷는다', async () => {
    useRobots.setState({ currentSerial: OWN.serial, lanOffer: { key: OWN.serial, serial: OWN.serial, name: OWN.serial } });
    w.at = OWN; w.attempt();
    await flush();
    expect(useRobot.getState().authNeeded).toBe(true);
    expect(useRobots.getState().lanOffer).toBeNull();
    await useRobots.getState().offerLanRobot();
    expect(useRobots.getState().lanOffer).toBeNull();
    w.at = N;
    await useRobots.getState().offerLanRobot();
    expect(useRobots.getState().lanOffer?.key).toBe(N.serial);
    w.at = OWN; useRobot.setState({ authNeeded: false });
    await useRobots.getState().offerLanRobot();
    expect(useRobots.getState().lanOffer?.key).toBe(OWN.serial);
  });
  it('따로 정한 비밀번호가 바뀌었으면 묻는다', async () => {
    useRobots.setState({ currentSerial: OWN.serial, passwords: { [OWN.serial]: 'before' } });
    await hopTo(OWN);
    expect(w.prompts).toEqual([OWN.serial]);
    expect(useRobots.getState().passwords).toEqual({ [OWN.serial]: OWN.pw });
  });
});

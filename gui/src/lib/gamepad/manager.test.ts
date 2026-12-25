import { beforeAll, beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({
  drive: false,
  axes: null as null | ((e: { deviceId: number; axes: Record<string, number> }) => void),
  btn: null as null | ((e: { deviceId: number; keyCode: number; label: string; down: boolean; repeat: number; canceled?: boolean }) => void),
  focusLost: null as null | (() => void),
  driveCb: null as null | ((on: boolean) => void),
  devices: null as null | ((e: { devices: unknown[] }) => void),
  osk: false,
  grab: false,
}));
const dev = {
  id: 0, name: 'pad', vendorId: 0, productId: 0, descriptor: 'pad', sources: 0,
  keys: Array.from({ length: 17 }, (_, i) => i), axes: [],
};

vi.mock('@/lib/gamepad/input', () => ({
  gamepadInput: {
    available: true,
    getDevices: () => [dev],
    onDevices: (cb: typeof h.devices) => { h.devices = cb; return () => {}; },
    onAxes: (cb: typeof h.axes) => { h.axes = cb; return () => {}; },
    onButton: (cb: typeof h.btn) => { h.btn = cb; return () => {}; },
    onFocusLost: (cb: () => void) => { h.focusLost = cb; return () => {}; },
  },
}));
vi.mock('@/lib/gamepad/profiles', async (orig) => {
  const m = await orig<typeof import('./profiles')>();
  return { ...m, matchProfile: m.baseProfile };
});
vi.mock('@/lib/connection', () => ({
  connection: { setAxes: vi.fn(), setTriggers: vi.fn(), setButtons: vi.fn(), releaseAll: vi.fn() },
}));
vi.mock('@/lib/cruise', () => ({ maybeCruise: vi.fn() }));
vi.mock('@/lib/osk/capture', () => ({ oskCapturing: () => h.osk, oskButton: vi.fn() }));
vi.mock('@/modules/registry', () => ({ activeRobotKind: () => null, gamepadCombos: [], gamepadGrab: { button: () => false, axes: () => h.grab } }));
vi.mock('@/store/gamepad', () => ({
  useGamepad: { getState: () => ({ devices: [dev], setDevices: () => {}, setActive: () => {} }) },
}));
vi.mock('@/store/settings', () => ({
  useSettings: {
    getState: () => ({ gpSensitivity: 50, gpDeadzone: 0, gpOneStick: false, gpAllButtons: true }),
    subscribe: () => () => {},
  },
}));
vi.mock('@/store/inputMode', () => ({
  getPadDriveNow: () => h.drive,
  onPadDriveChange: (cb: (on: boolean) => void) => { h.driveCb = cb; return () => {}; },
}));

import { connection } from '@/lib/connection';
import { maybeCruise } from '@/lib/cruise';
import { startGamepadManager, setPadBack, setPadNav, setPadButton } from './manager';
import { ptzPad, usePtzPad } from '@/store/ptzPad';

const back = vi.fn();
const nav = vi.fn();
const press = (keyCode: number, down: boolean) => h.btn!({ deviceId: 0, keyCode, label: '', down, repeat: 0 });
const stick = (x: number) => h.axes!({ deviceId: 0, axes: { 0: x, 1: 0, 2: 0, 3: 0 } });
const nonZero = (fn: unknown) =>
  (fn as ReturnType<typeof vi.fn>).mock.calls.some((c) => c.some((v) => (typeof v === 'number' && v !== 0) || (v instanceof Uint8Array && v.some(Boolean))));

beforeAll(() => { startGamepadManager(); setPadBack(back); setPadNav(nav); });
beforeEach(() => { vi.clearAllMocks(); stick(0); press(1, false); vi.clearAllMocks(); });

describe('게임패드 → 로봇 게이트', () => {
  it('조종 화면 밖: 스틱·버튼이 로봇에 안 나가고, B 는 뒤로다', () => {
    h.drive = false;
    stick(1);
    press(1, true);
    expect(nonZero(connection.setAxes)).toBe(false);
    expect(nonZero(connection.setButtons)).toBe(false);
    expect(back).toHaveBeenCalledTimes(1);
  });

  it('조종 화면: 스틱·버튼이 나간다', () => {
    h.drive = true;
    stick(1);
    press(1, true);
    expect(nonZero(connection.setAxes)).toBe(true);
    expect(nonZero(connection.setButtons)).toBe(true);
  });

  it('조종 화면 밖: 십자키·왼쪽 스틱은 포커스 이동, A 는 누르기 — 조종 화면에선 안 한다', () => {
    h.drive = false;
    press(13, true); press(13, false);
    press(0, true); press(0, false);
    stick(1); stick(0);
    expect(nav.mock.calls.map((c) => c[0])).toEqual(['down', 'press', 'right']);
    nav.mockClear();
    h.drive = true;
    press(13, true); press(13, false);
    stick(1); stick(0);
    expect(nav).not.toHaveBeenCalled();
  });

  it('조종 화면 밖: 걸어 둔 버튼 일은 처음 누를 때만 — 뗌·반복에선 안 한다', () => {
    const fn = vi.fn();
    setPadButton(fn);
    h.drive = false;
    press(5, true);
    h.btn!({ deviceId: 0, keyCode: 5, label: '', down: true, repeat: 1 });
    press(5, false);
    expect(fn.mock.calls).toEqual([['R1']]);
    setPadButton(null);
  });

  it('조종 화면: 걸어 둔 버튼 일은 혼자 눌렀다 뗄 때만 — 다른 버튼·트리거와 함께면(L1+B 걸음새 전환) 안 한다', () => {
    const fn = vi.fn();
    setPadButton(fn);
    h.drive = true;
    press(5, true);
    expect(fn).not.toHaveBeenCalled();
    press(5, false);
    expect(fn.mock.calls).toEqual([['R1']]);
    press(4, true); press(1, true); press(1, false); press(4, false);
    expect(fn).toHaveBeenCalledTimes(1);
    press(4, true); h.axes!({ deviceId: 0, axes: { 0: 0, 1: 0, 2: 0, 3: 0, 106: 1 } }); press(4, false);
    expect(fn).toHaveBeenCalledTimes(1);
    setPadButton(null);
  });

  it('조종 화면을 떠나는 순간 축·버튼을 0 으로 놓는다', () => {
    h.drive = true;
    stick(1);
    vi.clearAllMocks();
    h.drive = false;
    h.driveCb!(false);
    expect(connection.setAxes).toHaveBeenCalledWith('L', 0, 0);
    expect(connection.setButtons).toHaveBeenCalledWith(new Uint8Array(16));
  });

  it('창이 포커스를 잃으면(알림창·시스템 창·모달) 쥔 축·버튼을 0 으로 놓는다 — 그 사이 뗀 스틱은 앱에 안 온다', () => {
    h.drive = true;
    stick(1); press(5, true);
    vi.clearAllMocks();
    h.focusLost!();
    expect(connection.releaseAll).toHaveBeenCalled();
    expect(connection.setAxes).not.toHaveBeenCalled();
    expect(connection.setButtons).toHaveBeenCalledWith(new Uint8Array(16));
  });

  it('취소 뗌(포커스가 넘어가며 안드로이드가 쥔 키마다 보냄)은 뗄 때 일을 하지 않고 다 놓는다', () => {
    const fn = vi.fn();
    setPadButton(fn);
    h.drive = true;
    press(5, true);
    vi.clearAllMocks();
    h.btn!({ deviceId: 0, keyCode: 5, label: '', down: false, repeat: 0, canceled: true });
    expect(fn).not.toHaveBeenCalled();
    expect(connection.releaseAll).toHaveBeenCalled();
    expect(connection.setAxes).not.toHaveBeenCalled();
    expect(connection.setButtons).toHaveBeenCalledWith(new Uint8Array(16));
    press(5, false);
    expect(maybeCruise).not.toHaveBeenCalled();
    setPadButton(null);
  });

  it('패드가 없으면 포커스를 잃어도 건드리지 않는다 — 가상 조이스틱으로 조종 중일 수 있다', () => {
    h.devices!({ devices: [] });
    vi.clearAllMocks();
    h.focusLost!();
    const calls = [connection.releaseAll, connection.setAxes].map((f) => vi.mocked(f).mock.calls.length);
    h.devices!({ devices: [dev] });
    expect(calls).toEqual([0, 0]);
  });
});

describe('패드 PTZ 모드(store/ptzPad) — SELECT 로 켜면 오른쪽 스틱·트리거는 PTZ 로', () => {
  const sel = () => { press(8, true); press(8, false); };
  const calls = (fn: unknown) => (fn as ReturnType<typeof vi.fn>).mock.calls;

  it('켜면 로봇엔 오른쪽 스틱·트리거 0, 왼쪽 스틱은 그대로 — SELECT 자체도 로봇에 안 나간다', () => {
    h.drive = true;
    ptzPad.setAvailable(true);
    vi.clearAllMocks();
    sel();
    expect(usePtzPad.getState().on).toBe(true);
    expect(nonZero(connection.setButtons)).toBe(false);
    h.axes!({ deviceId: 0, axes: { 0: 0.6, 1: 0, 2: 1, 3: 0, 107: 1 } });
    expect(connection.setAxes).toHaveBeenCalledWith('R', 0, 0);
    expect(calls(connection.setAxes).some((c) => c[0] === 'L' && c[1] !== 0)).toBe(true);
    expect(nonZero(connection.setTriggers)).toBe(false);
    expect(usePtzPad.getState().x).toBeGreaterThan(0);
    expect(usePtzPad.getState().rt).toBe(1);
    sel();
    expect(usePtzPad.getState().on).toBe(false);
    h.axes!({ deviceId: 0, axes: { 0: 0, 1: 0, 2: 1, 3: 0 } });
    expect(calls(connection.setAxes).some((c) => c[0] === 'R' && c[1] !== 0)).toBe(true);
    ptzPad.setAvailable(false);
  });

  it('PTZ 화면이 아니면 SELECT 는 모드를 켜지 않고 로봇 쪽으로 간다', () => {
    h.drive = true;
    ptzPad.setAvailable(false);
    vi.clearAllMocks();
    press(8, true);
    expect(usePtzPad.getState().on).toBe(false);
    expect(nonZero(connection.setButtons)).toBe(true);
    press(8, false);
  });

  it('패드가 빠지거나 자판·모듈이 스틱을 가져가면 PTZ 값을 0 으로 — 남으면 마지막 오른쪽 스틱으로 한계까지 계속 돈다', () => {
    const right = () => h.axes!({ deviceId: 0, axes: { 0: 0, 1: 0, 2: 1, 3: 0, 107: 1 } });
    h.drive = true;
    ptzPad.setAvailable(true);
    sel();
    right();
    expect(usePtzPad.getState().x).toBeGreaterThan(0);
    h.devices!({ devices: [] });
    expect(usePtzPad.getState()).toMatchObject({ x: 0, y: 0, lt: 0, rt: 0 });
    h.devices!({ devices: [dev] });
    right();
    expect(usePtzPad.getState().x).toBeGreaterThan(0);
    h.osk = true; right(); h.osk = false;
    expect(usePtzPad.getState()).toMatchObject({ x: 0, rt: 0 });
    right();
    h.grab = true; right(); h.grab = false;
    expect(usePtzPad.getState()).toMatchObject({ x: 0, rt: 0 });
    ptzPad.setAvailable(false);
  });

  it('PTZ 화면을 벗어나면 모드가 꺼진다', () => {
    h.drive = true;
    ptzPad.setAvailable(true);
    sel();
    expect(usePtzPad.getState().on).toBe(true);
    ptzPad.setAvailable(false);
    expect(usePtzPad.getState().on).toBe(false);
  });
});

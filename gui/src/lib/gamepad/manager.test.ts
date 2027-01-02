import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { afterEach, beforeAll, beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({
  drive: false,
  axes: null as null | ((e: { deviceId: number; axes: Record<string, number> }) => void),
  btn: null as null | ((e: { deviceId: number; keyCode: number; label: string; down: boolean; repeat: number; canceled?: boolean }) => void),
  focusLost: null as null | (() => void),
  driveCb: null as null | ((on: boolean) => void),
  devices: null as null | ((e: { devices: unknown[] }) => void),
  osk: false,
  grab: false,
  plugged: null as null | unknown[],
  setDevices: vi.fn(),
  profiles: {} as Record<string, unknown>,
  hydrated: null as null | (() => void),
}));
const dev = {
  id: 0, name: 'pad', vendorId: 0, productId: 0, descriptor: 'pad', sources: 0,
  keys: Array.from({ length: 17 }, (_, i) => i), axes: [],
};

vi.mock('@/lib/gamepad/input', () => ({
  gamepadInput: {
    available: true,
    getDevices: () => h.plugged ?? [dev],
    onDevices: (cb: typeof h.devices) => { h.devices = cb; return () => {}; },
    onAxes: (cb: typeof h.axes) => { h.axes = cb; return () => {}; },
    onButton: (cb: typeof h.btn) => { h.btn = cb; return () => {}; },
    onFocusLost: (cb: () => void) => { h.focusLost = cb; return () => {}; },
  },
}));
vi.mock('@/lib/gamepad/profiles', async (orig) => {
  const m = await orig<typeof import('./profiles')>();
  return { ...m, matchProfile: (d: typeof dev) => h.profiles[d.descriptor] ?? m.baseProfile(d) };
});
vi.mock('@/lib/connection', () => ({
  connection: { setAxes: vi.fn(), setTriggers: vi.fn(), setButtons: vi.fn(), releaseAll: vi.fn() },
}));
vi.mock('@/lib/cruise', () => ({ maybeCruise: vi.fn() }));
vi.mock('@/lib/osk/capture', () => ({ oskCapturing: () => h.osk, oskButton: vi.fn() }));
vi.mock('@/modules/registry', () => ({ activeRobotKind: () => null, gamepadCombos: [], gamepadGrab: { button: () => false, axes: () => h.grab } }));
vi.mock('@/store/gamepad', () => ({
  useGamepad: { getState: () => ({ devices: [dev], setDevices: h.setDevices, setActive: () => {} }) },
}));
vi.mock('@/store/gamepadProfiles', () => ({
  useGamepadProfiles: { getState: () => ({ profiles: h.profiles }), persist: { onFinishHydration: (cb: () => void) => { h.hydrated = cb; return () => {}; } } },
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
import { startGamepadManager, refreshProfile, setPadBack, setPadNav, setPadButton } from './manager';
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

describe('브라우저가 배치를 모르는 패드는 매핑 마법사를 마쳐야 쓴다', () => {
  const unknown = { ...dev, id: 7, descriptor: 'unknown', standard: false };
  const plug = (...devices: unknown[]) => { h.plugged = devices; h.devices!({ devices }); };
  const frame = (over: Record<number, number> = {}) =>
    h.axes!({ deviceId: 7, axes: Object.fromEntries([0, 0, -1, 0, 0, -1, 0, 0].map((v, i) => [i, over[i] ?? v])) });
  const sent = () => [connection.setAxes, connection.setButtons, connection.setTriggers].some(nonZero);
  beforeEach(() => { h.drive = true; });
  afterEach(() => { h.profiles = {}; plug(dev); h.plugged = null; });

  it('마치기 전엔 로봇에 아무것도 안 나가고, 꽂힌 패드로 치지 않는다 — 화면 조이스틱이 남는다', () => {
    plug(unknown);
    frame();
    frame({ 1: -1 });
    h.btn!({ deviceId: 7, keyCode: 4, label: '', down: true, repeat: 0 });
    expect(sent()).toBe(false);
    expect(h.setDevices).toHaveBeenLastCalledWith([], unknown);
  });

  it.each([
    ['마법사를 저장하면', () => refreshProfile()],
    ['앱을 켤 때 저장된 배치가 늦게 읽혀 와도', () => h.hydrated!()],
  ])('%s 그 패드로 조종한다', (_, saved) => {
    plug(unknown);
    h.profiles = { unknown: { axes: { lx: 0, ly: 1, rx: 3, ry: 4 }, buttons: {}, restChecked: true } };
    saved();
    frame({ 1: -1 });
    expect((connection.setAxes as ReturnType<typeof vi.fn>).mock.lastCall).toEqual(['R', expect.closeTo(0), expect.closeTo(0)]);
    expect(connection.setAxes).toHaveBeenCalledWith('L', expect.closeTo(0), 1);
    expect(h.setDevices).toHaveBeenLastCalledWith([unknown], null);
  });

  it('옛 마법사가 저장한 배치(손 뗀 값을 안 봤다)는 다시 맞출 때까지 안 쓴다 — 트리거를 스틱으로 잡은 것일 수 있다', () => {
    h.profiles = { unknown: { axes: { lx: 5, ly: 2, rx: 2, ry: 3 }, buttons: {} } };
    plug(unknown);
    frame({ 1: -1 });
    expect(sent()).toBe(false);
    expect(h.setDevices).toHaveBeenLastCalledWith([], unknown);
  });

  it('아는 패드가 같이 꽂혀 있으면 그 패드로 조종한다', () => {
    plug(unknown, dev);
    stick(1);
    expect(connection.setAxes).toHaveBeenCalledWith('L', 1, expect.closeTo(0));
    expect(h.setDevices).toHaveBeenLastCalledWith([dev], unknown);
  });
});

describe('안드로이드 — 이름을 모르는 엑스박스형 패드', () => {
  const pad = {
    ...dev, id: 32, name: 'Generic X-Box pad', descriptor: 'ea01', vendorId: 0x1234, productId: 0x5678, sources: 0x01000511,
    keys: [96, 97, 99, 100, 102, 103, 106, 107, 108, 109, 110],
    axes: [0, 1, 11, 12, 13, 14, 15, 16].map((axis) => ({ axis, label: '', min: -1, max: 1, flat: 0 })),
  };
  const frame = (over: Record<number, number> = {}) => h.axes!({ deviceId: 32, axes: { 0: 0, 1: 0, 11: 0, 12: 0, 13: 0, 14: 0, 15: 0, 16: 0, ...over } });
  const plug = (p: unknown) => { h.devices!({ devices: [p] }); vi.clearAllMocks(); };
  beforeEach(() => { h.drive = true; });
  afterEach(() => { h.profiles = {}; h.devices!({ devices: [dev] }); });

  it('방아쇠를 당겼다 놓아도 로봇에 아무것도 안 나가고, 설정에서 마법사로 맞추게 한다', () => {
    h.devices!({ devices: [pad] });
    frame({ 11: 1 });
    frame({ 11: -1 });
    expect(nonZero(connection.setAxes)).toBe(false);
    expect(h.setDevices).toHaveBeenLastCalledWith([], pad);
  });

  it('마법사로 맞추면 진짜 오른쪽 스틱(RX·RY)으로 돌고, 쉬는 방아쇠(-1)는 안 읽는다', () => {
    h.profiles = { ea01: { axes: { lx: 0, ly: 1, rx: 12, ry: 13 }, buttons: {}, restChecked: true } };
    plug(pad);
    frame({ 11: -1, 14: -1 });
    expect(nonZero(connection.setAxes)).toBe(false);
    frame({ 11: -1, 14: -1, 12: 1 });
    expect(connection.setAxes).toHaveBeenCalledWith('R', 1, expect.closeTo(0));
  });

  it('방아쇠 축을 따로 알리는 이름난 패드는 그대로 Z·RZ 로 돈다', () => {
    plug({ ...pad, axes: [0, 1, 11, 14, 15, 16, 17, 18].map((axis) => ({ axis, label: '', min: -1, max: 1, flat: 0 })) });
    frame({ 11: 1 });
    expect(connection.setAxes).toHaveBeenCalledWith('R', 1, expect.closeTo(0));
  });
});

describe('안드로이드 — 앱이 뒤에 있는 동안 패드가 다시 붙거나 빠져도 앞으로 오면 안다', () => {
  const kt = readFileSync(join(__dirname, '../../../modules/gamepad-input/android/src/main/java/expo/modules/gamepadinput/GamepadInputModule.kt'), 'utf8');
  const onForeground = /OnActivityEntersForeground \{([^}]*)\}/.exec(kt)![1].replace(/\/\/.*/g, '');
  const pad = (id: number) => ({ ...dev, id, sources: 0x01000611 });
  const comeBack = (devices: unknown[]) => { if (onForeground.includes('emitDevices()')) h.devices!({ devices }); };
  beforeEach(() => { h.drive = true; h.devices!({ devices: [pad(7)] }); vi.clearAllMocks(); });
  afterEach(() => { h.devices!({ devices: [dev] }); });

  it('다시 붙은 패드(새 번호)의 스틱이 로봇에 나간다', () => {
    comeBack([pad(9)]);
    h.axes!({ deviceId: 9, axes: { 0: 0, 1: -1, 11: 0, 14: 0 } });
    expect(connection.setAxes).toHaveBeenCalledWith('L', expect.closeTo(0), 1);
  });

  it('빠진 패드는 목록에서 빠져 화면 조이스틱이 돌아온다', () => {
    comeBack([]);
    expect(h.setDevices).toHaveBeenLastCalledWith([], null);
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

  it('켜진 채 PTZ 화면이 사라지면 쥐고 있던 오른쪽 스틱·트리거는 놓을 때까지 로봇에도 카메라에도 안 간다', () => {
    const right = (v: number) => h.axes!({ deviceId: 0, axes: { 0: 0, 1: 0, 2: v, 3: 0, 107: v } });
    const toRobot = () => calls(connection.setAxes).some((c) => c[0] === 'R' && c[1] !== 0);
    h.drive = true;
    ptzPad.setAvailable(true);
    sel();
    right(1);
    ptzPad.setAvailable(false);
    vi.clearAllMocks();
    right(1);
    expect(toRobot()).toBe(false);
    expect(nonZero(connection.setTriggers)).toBe(false);
    expect(usePtzPad.getState().x).toBe(0);
    right(0);
    right(1);
    expect(toRobot()).toBe(true);
    right(0);
  });

  it('스틱을 놓은 채 PTZ 화면이 사라지면 잡아 두지 않는다 — 그 뒤 처음 민 오른쪽 스틱이 로봇으로 간다', () => {
    const right = (v: number) => h.axes!({ deviceId: 0, axes: { 0: 0, 1: 0, 2: v, 3: 0, 107: 0 } });
    const toRobot = () => calls(connection.setAxes).some((c) => c[0] === 'R' && c[1] !== 0);
    h.drive = true;
    ptzPad.setAvailable(true);
    sel();
    right(0);
    ptzPad.setAvailable(false);
    vi.clearAllMocks();
    right(1);
    expect(toRobot()).toBe(true);
    right(0);
  });

  it('놓은 스틱이 조금 쏠려 있어도(데드존 0) 잡아 둔 것이 풀린다', () => {
    const right = (v: number) => h.axes!({ deviceId: 0, axes: { 0: 0, 1: 0, 2: v, 3: 0, 107: 0 } });
    const toRobot = () => calls(connection.setAxes).some((c) => c[0] === 'R' && Math.abs(c[1] as number) > 0.5);
    h.drive = true;
    ptzPad.setAvailable(true);
    sel();
    right(1);
    ptzPad.setAvailable(false);
    right(0.004);
    vi.clearAllMocks();
    right(1);
    expect(toRobot()).toBe(true);
    right(0);
  });
});

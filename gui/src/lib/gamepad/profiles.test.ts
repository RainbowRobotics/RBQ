import { describe, it, expect } from 'vitest';
import { FRAME_INDEX, SAFE_SLOTS, baseProfile, layoutUnknown, withBaseFill, toDiagramKey, type ButtonRole, type GamepadProfile } from './profiles';
import type { GamepadDeviceInfo } from './input';

const JOY_BTN = [
  'J_A', 'J_B', 'J_X', 'J_Y', 'J_LB', 'J_RB', 'J_BACK', 'J_START',
  'J_LOGI', 'J_LJOY', 'J_RJOY', 'J_AR_U', 'J_AR_D', 'J_AR_R', 'J_AR_L', 'J_SELECT',
] as const;

const ROLE_TO_JOY_BTN: Record<ButtonRole, (typeof JOY_BTN)[number]> = {
  A: 'J_A', B: 'J_B', X: 'J_X', Y: 'J_Y',
  L1: 'J_LB', R1: 'J_RB', BACK: 'J_BACK', START: 'J_START', GUIDE: 'J_LOGI',
  L3: 'J_LJOY', R3: 'J_RJOY',
  DPAD_U: 'J_AR_U', DPAD_D: 'J_AR_D', DPAD_L: 'J_AR_L', DPAD_R: 'J_AR_R',
  SELECT: 'J_SELECT',
};

describe('FRAME_INDEX', () => {
  it('모든 역할이 이름이 같은 JoyBTN 슬롯에 실린다', () => {
    for (const [role, symbol] of Object.entries(ROLE_TO_JOY_BTN)) {
      expect(FRAME_INDEX[role as ButtonRole], role).toBe(JOY_BTN.indexOf(symbol));
    }
  });
  it('안전 모드는 L1·R1 만, 같은 자리에 — 옛 자리 10 은 오른쪽 스틱 누름이라 팔 로봇이 R1 에 일어섰다', () => {
    expect(SAFE_SLOTS).toEqual({ L1: JOY_BTN.indexOf('J_LB'), R1: JOY_BTN.indexOf('J_RB') });
  });
});

describe('toDiagramKey', () => {
  const webProfile: GamepadProfile = {
    id: 'web-standard', label: '웹 표준', axes: { lx: 0, ly: 1, rx: 2, ry: 3 },
    buttons: { 0: 'A', 1: 'B', 4: 'L1', 12: 'DPAD_U', 16: 'GUIDE' },
  };
  const androidProfile: GamepadProfile = {
    id: 'android-standard', label: 'Android 표준', axes: { lx: 0, ly: 1, rx: 11, ry: 14 },
    buttons: { 96: 'A', 97: 'B', 19: 'DPAD_U' },
  };
  const webDev: GamepadDeviceInfo = {
    id: 0, name: 'web pad', vendorId: 0, productId: 0, descriptor: 'web', sources: 0,
    keys: Array.from({ length: 17 }, (_, i) => i), axes: [],
  };
  const androidDev: GamepadDeviceInfo = { ...webDev, descriptor: 'android', sources: 0x01000411, keys: [96, 97, 19] };

  it('웹은 인덱스→역할→키코드로 번역한다', () => {
    expect(toDiagramKey(webDev, webProfile, 0)).toBe(96);
    expect(toDiagramKey(webDev, webProfile, 12)).toBe(19);
    expect(toDiagramKey(webDev, webProfile, 6)).toBe(-1);
  });

  it('네이티브(Android 코드)는 그대로 통과한다', () => {
    expect(toDiagramKey(androidDev, androidProfile, 96)).toBe(96);
  });
});

describe('withBaseFill', () => {
  const webDev = { id: 0, name: 'deck', vendorId: 0, productId: 0, descriptor: 'deck', sources: 0, keys: [], axes: [] } as GamepadDeviceInfo;
  const custom: GamepadProfile = { id: 'custom-deck', label: 'deck', axes: { lx: 0, ly: 1, rx: 2, ry: 3 }, buttons: {} };
  it('웹 커스텀 프로파일에 합성 트리거 코드 106/107 을 채운다', () => {
    const p = withBaseFill(custom, baseProfile(webDev));
    expect([p.axes.lt, p.axes.rt]).toEqual([106, 107]);
    expect(p.axes.rx).toBe(2);
  });
  it('트리거 없는 기기(UXV)는 없는 채로 둔다', () => {
    const uxv = { ...webDev, sources: 1, vendorId: 0x0483, productId: 0xa335 };
    expect(withBaseFill(custom, baseProfile(uxv)).axes.lt).toBeUndefined();
  });
  it('마법사가 안 묻는 버튼(X·Y·L3·R3·START)은 기본 배치로, 마법사가 옮긴 키·역할은 그대로', () => {
    const wiz: GamepadProfile = { ...custom, buttons: { 2: 'A', 1: 'B', 4: 'L1', 5: 'R1', 12: 'DPAD_U' }, presentKeys: [2, 1, 4, 5, 12] };
    const p = withBaseFill(wiz, baseProfile(webDev));
    expect(p.buttons[2]).toBe('A');
    expect(p.buttons[0]).toBeUndefined();
    expect([p.buttons[3], p.buttons[10], p.buttons[11], p.buttons[9]]).toEqual(['Y', 'L3', 'R3', 'START']);
    expect(p.presentKeys).toEqual(expect.arrayContaining([3, 10, 11, 9]));
  });
});

describe('안드로이드·iOS 에서 지금 되는 패드의 기본 배치는 그대로다', () => {
  const nat = (axes: number[], keys: number[] = [96, 97, 99, 100, 102, 103, 106, 107, 108, 109, 110], over: Partial<GamepadDeviceInfo> = {}): GamepadDeviceInfo => ({
    id: 1, name: 'pad', vendorId: 0x1234, productId: 0x5678, descriptor: 'pad', sources: 0x01000511,
    keys, axes: axes.map((axis) => ({ axis, label: '', min: -1, max: 1, flat: 0 })), ...over,
  });
  const L2R2 = [96, 97, 98, 99, 100, 101, 102, 103, 104, 105, 106, 107, 108, 109, 110];
  it.each([
    ['이름난 엑스박스 유선(LTRIGGER·RTRIGGER)', nat([0, 1, 11, 14, 15, 16, 17, 18])],
    ['이름난 엑스박스 블루투스(BRAKE·GAS)', nat([0, 1, 11, 14, 15, 16, 22, 23])],
    ['듀얼센스', nat([0, 1, 11, 14, 15, 16, 17, 18], L2R2)],
    ['8BitDo 류(BRAKE·GAS + L2·R2 키)', nat([0, 1, 11, 14, 15, 16, 22, 23], L2R2)],
    ['방아쇠 축 없는 표준 패드', nat([0, 1, 11, 14, 15, 16])],
    ['방아쇠를 RX·RY 로 내는 패드(Z·RZ 는 오른쪽 스틱, L2·R2 키도 있다)', nat([0, 1, 11, 12, 13, 14, 15, 16], L2R2)],
    ['여섯 축에 방아쇠 축이 따로 있는 패드', nat([0, 1, 11, 12, 13, 14, 15, 16, 17, 18])],
    ['iOS', nat([0, 1, 11, 14, 15, 16, 17, 18], L2R2, { sources: 0x01000411 })],
  ])('%s', (_, dev) => {
    expect(layoutUnknown(dev)).toBe(false);
    expect(baseProfile(dev)).toMatchObject({ id: 'android-standard', axes: { lx: 0, ly: 1, rx: 11, ry: 14, hatX: 15, hatY: 16, lt: 17, rt: 18 } });
  });
  it('UXV 는 신고 목록이 어떻든 실측 배치다', () => {
    const uxv = nat([0, 1, 11, 12, 13, 14, 15, 16], undefined, { vendorId: 0x0483, productId: 0xa335 });
    expect(layoutUnknown(uxv)).toBe(false);
    expect(baseProfile(uxv)).toMatchObject({ id: 'uxv-navigator-tab3', axes: { lx: 0, ly: 1, rx: 11, ry: 14 } });
  });
  it('스팀덱·표준 웹 패드는 웹 표준이다', () => {
    const deck = nat([0, 1, 2, 3], undefined, { sources: 0, standard: true });
    expect(layoutUnknown(deck)).toBe(false);
    expect(baseProfile(deck)).toMatchObject({ id: 'web-standard', axes: { lx: 0, ly: 1, rx: 2, ry: 3, lt: 106, rt: 107 } });
  });
  it('이름을 모르는 엑스박스형 패드(방아쇠가 Z·RZ, 오른쪽 스틱이 RX·RY)는 배치를 모른다 — 스틱은 마법사가 정한 것만 쓴다', () => {
    const pad = nat([0, 1, 11, 12, 13, 14, 15, 16]);
    expect(layoutUnknown(pad)).toBe(true);
    expect(baseProfile(pad)).toMatchObject({ id: 'android-standard', axes: { lx: -1, ly: -1, rx: -1, ry: -1, hatX: 15, hatY: 16 } });
  });
});

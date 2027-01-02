import { readFileSync } from 'node:fs';
import { beforeEach, describe, expect, it, vi } from 'vitest';
import { mount } from '@/testing/miniReact';
import type { RobotStatus } from '@/types/robot';

let beeps = 0;
const nothing = new Proxy({}, { has: (_, k) => k !== 'then', get: (_, k) => (k === 'then' ? undefined : () => undefined) });
const src = readFileSync(new URL('../app/_layout.tsx', import.meta.url), 'utf8');
const own = ['react', '@/store/robot', '@/store/settings', '@/components/SignalStrength'];
for (const [, path] of src.matchAll(/^(?:import|.* from) '([^']+)';/gm)) {
  if (!own.includes(path)) vi.doMock(path, () => nothing);
}
vi.doMock('@/store/settings', () => ({ useSettings: (f: (s: unknown) => unknown) => f({ notifyBeep: true, batteryLowBeep: true }), useSettingsHydrated: () => true }));
vi.doMock('@/components/SignalStrength', () => ({ warnBeep: () => { beeps++; } }));

const { useRobot } = await import('./robot');
const { BatteryLowBeep } = await import('@/app/_layout');
const { useFeatures } = await import('./capability');
const { useTelemetry } = await import('./telemetry');
const s = () => useRobot.getState();
const status = (pct: number, volt: number) => s().applyRobot({ battery_pct: pct, battery_voltage: volt } as RobotStatus);
const body = (can_fd: boolean, ...found: boolean[]) => {
  useFeatures.setState({ features: { can_fd } as never });
  useTelemetry.setState({ robot: { battery: { packs: found.map((connected) => ({ connected, pct: 0 })) } } as never });
};

describe('배터리 부족 소리', () => {
  let m: ReturnType<typeof mount>;
  const step = (...todo: (() => void)[]) => { for (const f of todo) { f(); m.update(); } return beeps; };
  const connect = () => s().setConn('connected');
  const drop = () => s().setConn('disconnected');
  beforeEach(() => {
    useRobot.setState(useRobot.getInitialState(), true); useFeatures.setState({ features: null }); useTelemetry.setState({ robot: undefined }); beeps = 0;
    m = mount(() => BatteryLowBeep());
  });

  it('80 % 인 로봇에 처음 붙으면 울리지 않는다', () => { expect(step(connect, () => status(80, 52))).toBe(0); });
  it('정말 12 % 면 한 번 울리고, 그 뒤로는 조용하다', () => { expect(step(connect, () => status(12, 47), () => status(11, 47))).toBe(1); });
  it('12 % 인 로봇에서 끊고 90 % 인 로봇에 붙어도 앞 로봇 값으로 울리지 않는다', () => {
    step(connect, () => status(12, 47), drop);
    beeps = 0;
    expect(step(connect, () => status(90, 53))).toBe(0);
  });
  it('배터리가 적은 로봇에 다시 붙으면 다시 한 번 울린다', () => {
    step(connect, () => status(12, 47), drop);
    beeps = 0;
    expect(step(connect, () => status(12, 47))).toBe(1);
  });
  it('로봇도 아직 못 읽은 0 %·0 V(켜지는 중·시뮬)는 부족이 아니다', () => { expect(step(connect, () => status(0, 0), () => status(80, 52))).toBe(0); });
  it('전압이 오는 0 % 는 부족이다', () => { expect(step(connect, () => status(0, 44))).toBe(1); });
  it('CAN FD 로봇이 팩을 아직 못 찾은 동안의 0 %·53 V(전압은 전원 보드 것)는 부족이 아니다', () => {
    body(true, false, false);
    expect(step(connect, () => status(0, 53))).toBe(0);
    expect(s().battPct).toBeNull();
    body(true, true, true);
    expect(step(() => status(80, 53))).toBe(0);
    expect(s().battPct).toBe(80);
  });
  it('붙은 직후 첫 상태가 features 답보다 먼저 와도 — 그 상태에 실린 기동 정보로 CAN FD 를 안다', () => {
    body(true, false, false);
    useFeatures.setState({ features: null });
    expect(step(connect, () => s().applyRobot({ battery_pct: 0, battery_voltage: 53, autostart: { can_fd: true } } as RobotStatus))).toBe(0);
  });
  it.each([[0, 53], [0, 44], [5, 45], [12, 47]])('CAN FD 로봇의 팩이 하나라도 잡혀 있으면 %d %%·%d V 는 부족이다', (pct, volt) => {
    body(true, false, true);
    expect(step(connect, () => status(pct, volt))).toBe(1);
  });
  it('CAN FD 로봇이 팩을 놓쳤어도 잔량이 오면 그 값을 믿는다', () => { body(true, false, false); expect(step(connect, () => status(12, 47))).toBe(1); });
  it('팩 감지를 아직 못 받았으면 0 % 를 부족으로 본다', () => {
    useFeatures.setState({ features: { can_fd: true } as never });
    expect(step(connect, () => status(0, 53))).toBe(1);
  });
  it('CAN FD 가 아닌 로봇은 팩 감지가 꺼져 있어도 0 % 는 부족이다', () => { body(false, false, false); expect(step(connect, () => status(0, 44))).toBe(1); });
});

import { describe, it, expect } from 'vitest';
import { attachedOusterSlots } from './robotTf';
import type { SensorState } from './sensorState';

const base: Omit<SensorState, 'name' | 'connected'> = {
  attached: false, powered: true, detected: false, idle: false, sleep: false, running: false, failed: false,
  rgb: false, rgbOn: false, ir: false, irOn: false, depth: false, depthOn: false,
  projector: false, projectorOn: false, sensorEnabled: true, commUsb: false, commLan: false,
  camCalibRunning: false, camCalibSuccess: false, camCalibStep: 0, day: false, night: false, zoom: 0, errorId: 0, usbLink: 0,
  fps: [0, 0, 0],
};
const S = (name: string, connected = false): SensorState => ({ ...base, name, connected });
const states = (s11: SensorState, s12: SensorState): SensorState[] => [...Array.from({ length: 11 }, () => S('')), s11, s12];

describe('attachedOusterSlots', () => {
  it('설정만 Ouster 이고 센서가 없으면(connected=false) 그리지 않는다', () => {
    expect(attachedOusterSlots(states(S('OS1'), S('')))).toEqual([]);
  });
  it('찾았거나 점이 오는 Ouster 칸만', () => {
    expect(attachedOusterSlots(states(S('OS1'), S('OS0', true)))).toEqual([12]);
    expect(attachedOusterSlots(states(S('OS1', true), S('OS0', true)))).toEqual([11, 12]);
  });
  it('Livox 칸은 Ouster 가 아니다', () => {
    expect(attachedOusterSlots(states(S('LVX', true), S('LVX', true)))).toEqual([]);
  });
  it('센서 상태를 아직 못 받았으면 없음', () => {
    expect(attachedOusterSlots(undefined)).toEqual([]);
    expect(attachedOusterSlots([])).toEqual([]);
  });
});

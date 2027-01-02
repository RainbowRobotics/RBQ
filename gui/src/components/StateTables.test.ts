import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount } from '@/testing/miniReact';
import { parseRobotState, type RobotState } from '@/lib/robotState';

const h = vi.hoisted(() => ({
  arm: 'rba1', robot: undefined as unknown,
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])),
}));
vi.mock('react-native', () => ({ ...h.stub('View', 'Text'), StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: { greenTx: 'GRN', redTx: 'RED', amberTx: 'ORG', dim: 'GRY' }, radius: {} }) }));
vi.mock('@/lib/dashType', () => h.stub('useDashType'));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f({ robot: h.robot }) }));
vi.mock('@/store/capability', () => ({ useFeatureArm: () => h.arm, useFeatureCanFd: () => true, useFeatureWheel: () => false, useHasArm: () => true }));
vi.mock('@/store/robot', () => ({ useRobot: () => 'robot' }));
vi.mock('@/store/robots', () => ({ useRobots: () => 'real', SIM_SERIAL: 'sim' }));
vi.mock('@/lib/simulatedRobot', () => ({ useSimulatedRobot: () => false }));
vi.mock('@/lib/spectating', () => ({ useNotMine: () => false }));
vi.mock('@/lib/rest', () => ({ actions: {} }));
vi.mock('@/components/panels/PowerPanel', () => ({ DRIVE_RAILS: [], PDU_RAILS: [] }));
vi.mock('@/components/dashboard/cards', () => h.stub('SubHead'));
vi.mock('@/components/panels/FdPortPanelArt', () => h.stub('FdPortPanelArt'));
vi.mock('@/components/panels/V2PortPanelArt', () => h.stub('V2PortPanelArt'));
vi.mock('@/components/PowerRowSwitch', () => h.stub('PowerRowSwitch', 'changePower'));
vi.mock('@/components/PowerBootCell', () => ({ PowerBootCell: 'PowerBootCell', useFdBootPower: () => ({ boot: null }) }));
vi.mock('@/components/ui/ConfirmModal', () => h.stub('ConfirmModal'));

import { StateTables } from './StateTables';

const FET_RUN = 0x0003, PS1 = 0x4000, JAM = 0x0100;
const frame = (words: number[], connected = 1): RobotState => {
  const dv = new DataView(new ArrayBuffer(592));
  dv.setUint8(40, 1);
  dv.setUint8(224, 12 + words.length);
  words.forEach((w, i) => { const o = 228 + (12 + i) * 16; dv.setUint8(o, connected); dv.setUint16(o + 4, w, true); });
  return parseRobotState(dv.buffer);
};
const row = (i: number) => {
  const m = mount(() => StateTables({ sections: ['arm'] }));
  const { cells, colors } = findAll(m.tree, (e) => Array.isArray(e.props.rows))[0].props.rows[i];
  return { status: [cells[1], colors[1]], err: [cells[2], colors[2]] };
};
const GRIP = 6;
const arm = (grip: number, joint = FET_RUN, connected = 1) => frame([...Array(6).fill(joint), grip], connected);

describe('팔 표의 그리퍼 줄(RBA-1)', () => {
  beforeEach(() => { h.arm = 'rba1'; });

  it('원점이 잡히면 오류가 아니라 H 로 보인다', () => {
    h.robot = arm(FET_RUN | PS1);
    expect(row(GRIP)).toEqual({ status: ['C·H·R', 'GRN'], err: ['-', 'GRY'] });
  });
  it('원점을 못 잡았으면 H 가 비어 있다', () => {
    h.robot = arm(FET_RUN);
    expect(row(GRIP)).toEqual({ status: ['C·-·R', 'ORG'], err: ['-', 'GRY'] });
  });
  it('원점이 잡힌 뒤의 진짜 오류는 그대로 빨갛다', () => {
    h.robot = arm(FET_RUN | PS1 | JAM);
    expect(row(GRIP).err).toEqual(['JAM', 'RED']);
  });
  it('보드 응답이 끊기면 마지막 원점 값이 남아 있어도 빨갛다 — 팔 관절 줄과 같다', () => {
    h.robot = arm(FET_RUN | PS1, FET_RUN, 0);
    expect(row(GRIP).status).toEqual(['N·H·R', 'RED']);
    expect(row(0).status).toEqual(['N·-·R', 'RED']);
  });
});

it('RB1 팔은 같은 비트가 위치 한계 오류라 그대로 PS1 이다', () => {
  h.arm = 'rb1';
  h.robot = arm(FET_RUN, FET_RUN | PS1);
  expect(row(0)).toEqual({ status: ['C·-·R', 'ORG'], err: ['PS1', 'RED'] });
});

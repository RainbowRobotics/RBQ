import { describe, it, expect, vi } from 'vitest';
import { createElement, type ReactNode } from 'react';
// @ts-expect-error
import { renderToStaticMarkup } from 'react-dom/server';

const ui = vi.hoisted(() => ({ press: [] as (() => void)[], sent: [] as unknown[] }));
const box = vi.hoisted(() => ({ children }: { children?: ReactNode }) => children ?? null);
const none = vi.hoisted(() => () => null);
vi.mock('react-native', () => ({ View: box, Text: box, ScrollView: box, StyleSheet: { create: (s: unknown) => s, absoluteFill: {} }, useWindowDimensions: () => ({ width: 1280, height: 800 }),
  Platform: { OS: 'android', select: (o: { android?: unknown; default?: unknown }) => o.android ?? o.default } }));
vi.mock('expo-router', () => ({ useRouter: () => ({}) }));
vi.mock('expo-linear-gradient', () => ({ LinearGradient: box }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {}, fonts: {} }) }));
vi.mock('@/components/anim', () => ({ Tappable: ({ onPress, disabled, children }: { onPress: () => void; disabled?: boolean; children?: ReactNode }) => {
  if (!disabled) ui.press.push(onPress);
  return children ?? null;
} }));
vi.mock('@/components/Icon', () => ({ Icon: none }));
vi.mock('@/components/DoneToast', () => ({ notify: none }));
vi.mock('@/components/ui/overlays', () => ({ Popover: box, Modal: box }));
vi.mock('@/components/ui/controls', () => ({ Slider: none, Toggle: none, Segmented: none }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: none }));
vi.mock('@/components/control/RecoveryPanel', () => ({ RecoveryPanel: none }));
vi.mock('@/components/control/healthCheck', () => ({ healthCheckBlock: none }));
vi.mock('@/components/control/VisionPopover', () => ({ tell: none }));
vi.mock('@/components/control/ToolRail', () => ({ dockAnchor: none }));
vi.mock('@/components/control/ArmAutoStartModal', () => ({ ArmAutoStartModal: none }));
vi.mock('@/components/panels/AutostartDetail', () => ({ AutostartDetail: none }));
vi.mock('@/store/robots', () => ({ useRobots: Object.assign(() => null, { getState: () => ({}), subscribe: none }), useRobotReady: none, SIM_SERIAL: '__sim__' }));
vi.mock('@/lib/robotTlsPlatform', () => ({ robotTlsPlatform: { base: none } }));
vi.mock('@/lib/media', () => ({ media: {}, useMedia: none, soundPath: none }));
vi.mock('@/lib/sounds', () => ({ SOUNDS: [] }));
vi.mock('@/lib/ptt', () => ({ ptt: {}, usePtt: none }));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/lib/commandBus', () => ({ dcCommand: async (_m: string, _path: string, body: { user_command?: number }) => { ui.sent.push(body.user_command); return {}; } }));

import { useRobot } from '@/store/robot';
import { AutoStartSteps } from '@/components/panels/CommissioningPanel';
import { SignalPopover } from '@/components/control/overlays';

function pressAll(el: ReactNode, robot: { imu: boolean; can_bus: boolean; find_pose: boolean }): unknown[] {
  Object.assign(useRobot.getInitialState(), { isMine: true, robot: { ...robot, control_started: false } });
  ui.press = []; ui.sent = [];
  expect(renderToStaticMarkup(el)).toMatch(/HOMING|FindPose/);
  ui.press.forEach((f) => f());
  return ui.sent;
}

const screens: [string, ReactNode][] = [
  ['자동 기동 창의 단계 칩', createElement(AutoStartSteps)],
  ['시스템 종합 상태의 줄', createElement(SignalPopover, { onClose: () => {}, autoStart: true })],
];

describe.each(screens)('%s', (_name, el) => {
  it('IMU 표시가 이미 서 있으면 CAN·FindPose 만 따로 돌리지 않는다', () => {
    expect(pressAll(el, { imu: true, can_bus: false, find_pose: false })).toEqual([]);
    expect(pressAll(el, { imu: true, can_bus: true, find_pose: false })).toEqual([]);
  });
  it('IMU 표시가 꺼져 있으면(기동 전·비상정지 뒤) 종전대로 한 단계씩 돌린다', () => {
    expect(pressAll(el, { imu: false, can_bus: false, find_pose: false })).toEqual([100, 101]);
  });
});

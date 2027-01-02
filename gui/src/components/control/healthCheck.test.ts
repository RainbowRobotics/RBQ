import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, press } from '@/testing/miniReact';
import { healthCheckBlock } from './healthCheck';

const h = vi.hoisted(() => ({ robot: undefined as { gaitId: number } | undefined, send: vi.fn(async () => {}), notify: vi.fn(), close: vi.fn() }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', ScrollView: 'ScrollView', StyleSheet: { create: (s: unknown) => s }, Platform: { OS: 'web' }, useWindowDimensions: () => ({ height: 800, width: 1280 }) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: Object.assign(() => undefined, { getState: () => ({ robot: h.robot }) }) }));
vi.mock('@/store/robot', () => ({ useRobot: () => undefined }));
vi.mock('@/store/settings', () => ({ useSettings: () => 1, useAccessLevel: () => 1 }));
vi.mock('@/store/capability', () => ({ useFeatures: () => undefined, useFeatureCanFd: () => false, useFeatureWheel: () => false, useHasArm: () => false }));
vi.mock('@/store/frontFootMode', () => ({ useFrontFootMode: () => 'world' }));
vi.mock('@/lib/userCommand', () => ({ sendUserCommand: h.send }));
vi.mock('@/components/DoneToast', () => ({ notify: h.notify }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
vi.mock('@/components/ui/overlays', () => ({ Popover: 'Popover', Modal: 'Modal' }));
vi.mock('@/modules/registry', () => ({ useVisiblePositionTools: () => [], robotVersionDef: () => undefined, useRobotKind: () => undefined, motionGroups: [] }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {} }) }));
vi.mock('expo-linear-gradient', () => ({ LinearGradient: 'LinearGradient' }));
vi.mock('expo-router', () => ({ useRouter: () => ({}) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/controls', () => ({}));
vi.mock('@/components/control/RecoveryPanel', () => ({ RecoveryPanel: 'RecoveryPanel' }));
vi.mock('@/components/control/VisionPopover', () => ({}));
vi.mock('@/components/control/ToolRail', () => ({}));
vi.mock('@/components/control/ArmAutoStartModal', () => ({}));
vi.mock('@/components/panels/AutostartDetail', () => ({}));
vi.mock('@/components/panels/CommissioningPanel', () => ({}));
vi.mock('@/store/viewport', () => ({}));
vi.mock('@/store/autoStart', () => ({}));
vi.mock('@/store/visionToggles', () => ({}));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/lib/rest', () => ({ actions: {} }));
vi.mock('@/lib/media', () => ({}));
vi.mock('@/lib/ptt', () => ({}));
vi.mock('@/lib/sounds', () => ({ SOUNDS: [] }));
vi.mock('@/lib/gait', () => ({ gait: {}, RL_GAIT: {} }));
vi.mock('@/lib/useFocusedInterval', () => ({}));
vi.mock('@/lib/commissioning', () => ({}));
vi.mock('@/lib/spectating', () => ({}));
vi.mock('@/lib/robotOrbit', () => ({}));

import { MotionGridModal } from './overlays';

describe('healthCheckBlock — 로봇이 말없이 버리는 상태를 앱이 먼저 말한다', () => {
  it.each([1, 2, 30, 48])('gait %i 는 할 수 있다', (gaitId) => { expect(healthCheckBlock({ gaitId })).toBeNull(); });
  it.each([-2, -1, 0])('gait %i(넘어짐·꺼짐·앉음)는 서 있지 않다고', (gaitId) => { expect(healthCheckBlock({ gaitId })).toContain('서 있지 않습니다'); });
  it.each([3, 4, 9, 10])('gait %i(걷기·계단·팔 조작·도킹)는 세우라고', (gaitId) => { expect(healthCheckBlock({ gaitId })).toContain('STAND 로 세운 뒤'); });
  it('상태를 못 받으면 그렇다고', () => { expect(healthCheckBlock(undefined)).toContain('로봇 상태를 받고 있지 않습니다'); });
});

describe('명령 선택 › 로봇 점검', () => {
  beforeEach(() => { vi.clearAllMocks(); });
  const open = (gaitId: number) => {
    h.robot = { gaitId };
    const m = mount(() => MotionGridModal({ onClose: h.close, danger: true }));
    press(m.tree, '로봇 점검'); m.update();
    return { m, confirm: findAll(m.tree, (e) => e.type === 'ConfirmModal')[0] };
  };
  it('서 있으면 확인을 받은 뒤에만 보낸다', () => {
    const { confirm } = open(1);
    expect(h.send).not.toHaveBeenCalled();
    confirm.props.onConfirm();
    expect(h.send).toHaveBeenCalledTimes(1);
    expect(h.close).toHaveBeenCalled();
  });
  it('앉아 있으면 창 없이 이유를 알리고 안 보낸다', () => {
    const { confirm } = open(0);
    expect(confirm).toBeUndefined();
    expect(h.notify).toHaveBeenCalledWith(expect.stringContaining('서 있지 않습니다'), 'warn');
    expect(h.send).not.toHaveBeenCalled();
  });
  it('확인 창을 둔 사이 걷기 시작했으면 안 보낸다', () => {
    const { confirm } = open(1);
    h.robot = { gaitId: 3 };
    confirm.props.onConfirm();
    expect(h.send).not.toHaveBeenCalled();
    expect(h.notify).toHaveBeenCalledWith(expect.stringContaining('STAND 로 세운 뒤'), 'warn');
  });
});

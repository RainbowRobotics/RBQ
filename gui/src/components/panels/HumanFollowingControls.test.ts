import { beforeEach, describe, expect, it, vi } from 'vitest';
import { PROGRAM, QUADWALK_CMD } from '@/lib/robotState';
import { rest, VISION_PROGRAM } from '@/lib/rest';
import { HumanFollowingControls } from './HumanFollowingControls';

const robot = { ip: 'robot', via: 'remote', conn: 'connected', isMine: true };
const telemetry = {
  motionConn: 'connected', visionConn: 'connected', lastRobotAt: 0,
  robot: { followingRunning: true, followingStartReady: true },
  visionPrograms: { [VISION_PROGRAM.HumanFollowing]: { running: true } },
};
vi.mock('@/store/robot', () => ({ useRobot: Object.assign(
  (select: (s: typeof robot) => unknown) => select(robot), { getState: () => robot },
) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: Object.assign(
  (select: (s: typeof telemetry) => unknown) => select(telemetry), { getState: () => telemetry },
) }));
vi.mock('@/lib/rest', () => ({ rest: { commandStruct: vi.fn() }, VISION_PROGRAM: { HumanFollowing: 9 } }));
vi.mock('@/lib/webrtcClient', () => ({}));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {} }) }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text' }));
vi.mock('react-native-safe-area-context', () => ({}));
vi.mock('@/rb/components/RBDialog', () => ({}));
vi.mock('@/rb/components/RBOverlayModal', () => ({}));
vi.mock('@/rb/components/RBSwitch', () => ({}));
vi.mock('@/rb/components/RBBadge', () => ({}));
vi.mock('@/components/Icon', () => ({}));
vi.mock('@/components/control/overlays', () => ({ ActTile: 'ActTile' }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
vi.mock('./settings/common', () => ({ SBtn: 'SBtn' }));

let confirm = false;
function setConfirm(open: boolean) { confirm = open; }
function noop() {}
vi.mock('react', async importOriginal => ({
  ...await importOriginal<typeof import('react')>(),
  useEffect: () => {},
  useRef: (current: unknown) => ({ current }),
  useState: (initial: unknown) => initial === false
    ? [confirm, setConfirm]
    : [initial, noop],
}));

function button(control: 'stop' | 'walk', type: string) {
  const view = HumanFollowingControls({ control });
  const child = view?.props.children.find((c: { type?: string } | null) => c?.type === type);
  expect(child).toBeDefined();
  expect(child.props.disabled).not.toBe(true);
  return child.props;
}

beforeEach(() => {
  vi.clearAllMocks();
  confirm = false;
  Object.assign(robot, { ip: 'robot', via: 'remote', conn: 'connected', isMine: true });
  telemetry.motionConn = 'connected';
  telemetry.lastRobotAt = Date.now();
  telemetry.robot.followingRunning = true;
});

describe('사람 추종 명령', () => {
  it.each([
    ['remote', 'stop', 'SBtn'],
    ['remote', 'walk', 'ActTile'],
    ['direct', 'stop', 'SBtn'],
    ['direct', 'walk', 'ActTile'],
  ] as const)('%s 연결에서 %s 버튼으로 추종을 중지한다', async (via, control, type) => {
    robot.via = via;
    await button(control, type).onPress();
    expect(rest.commandStruct).toHaveBeenCalledExactlyOnceWith(
      robot.ip, PROGRAM.QuadWalk, QUADWALK_CMD.HUMAN_FOLLOWING, { char: [0] });
  });

  it.each(['remote', 'direct'])('%s 연결에서 시작은 직접 연결에만 허용한다', async via => {
    robot.via = via;
    telemetry.robot.followingRunning = false;
    button('walk', 'ActTile').onPress();
    await button('walk', 'ConfirmModal').onConfirm();
    if (via === 'remote') expect(rest.commandStruct).not.toHaveBeenCalled();
    else expect(rest.commandStruct).toHaveBeenCalledExactlyOnceWith(
      robot.ip, PROGRAM.QuadWalk, QUADWALK_CMD.HUMAN_FOLLOWING, { char: [1] });
  });

  it.each([
    ['제어권 반납', () => { robot.isMine = false; }],
    ['연결 단절', () => { robot.conn = 'disconnected'; }],
    ['로봇 변경', () => { robot.ip = 'other'; }],
    ['상태 수신 중단', () => { telemetry.motionConn = 'connecting'; }],
    ['추종 종료', () => { telemetry.robot.followingRunning = false; }],
  ] as const)('버튼 표시 후 %s 시 중지를 보내지 않는다', async (_, change) => {
    const stop = button('stop', 'SBtn');
    change();
    await stop.onPress();
    expect(rest.commandStruct).not.toHaveBeenCalled();
  });
});

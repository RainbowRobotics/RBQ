import { beforeEach, describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({
  accept: true, openGroup: null as string | null, gait: 1, annotationMode: true, paths: [] as string[],
  external: vi.fn(async (_ip: string, _on: boolean) => {}), motion: vi.fn(), noop: () => {},
}));
const robot = () => ({ ip: 'robot', robot: { gait_id: h.gait } });
vi.mock('@/store/robot', () => ({ useRobot: Object.assign((f: (s: unknown) => unknown) => f(robot()), { getState: () => robot() }) }));
const settings = { accessLevel: 3, slamVersion: 0 };
vi.mock('@/store/settings', () => ({ useSettings: Object.assign((f: (s: unknown) => unknown) => f(settings), { getState: () => settings }) }));
vi.mock('@/lib/slamnav', () => ({
  slamCmd: async (_path: string, _body?: unknown, onOk?: (r: unknown) => void) => { if (h.accept) onOk?.({}); return h.accept; },
  slamStart: async (path: string, onStarted: () => void) => { h.paths.push(path); if (h.accept) onStarted(); return h.accept; },
  setSlamResult: () => {}, useSlamnav: (f: (s: unknown) => unknown) => f({}), useSlamnavSession: () => {},
  useSlamUi: () => ({ annotationMode: h.annotationMode, raw: { ctrl: {} } }),
}));
vi.mock('@/lib/rest', () => ({ actions: { gamepadExternal: h.external, visionProgram: async () => {} } }));
vi.mock('@/lib/connection', () => ({ connection: { sendMotion: h.motion } }));
vi.mock('@/lib/slamEdit', () => ({ slamAnnotSave: async () => true }));
vi.mock('@/lib/visionSources', () => ({ useAvailableSources: () => [] }));
vi.mock('@/lib/visionProgramStates', () => ({ slamLidarNotReady: () => false }));
vi.mock('@/store/viewport', () => ({ useViewport: () => h.noop }));
vi.mock('@/store/deviceToggles', () => ({ useDeviceToggles: () => false }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: () => false }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {} }) }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', StyleSheet: { create: (s: unknown) => s }, Platform: { OS: 'web' }, useWindowDimensions: () => ({ height: 800, width: 1280 }) }));
vi.mock('react-native-safe-area-context', () => ({ useSafeAreaInsets: () => ({ right: 0 }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/ui/overlays', () => ({ Popover: 'Popover' }));
vi.mock('@/components/ui/controls', () => ({ Segmented: 'Segmented' }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));
vi.mock('@/components/control/ToolRail', () => ({ railAnchor: () => ({}) }));
vi.mock('react', async (importOriginal) => ({
  ...await importOriginal<typeof import('react')>(),
  useEffect: () => {}, useRef: (current: unknown) => ({ current }),
  useState: (initial: unknown) => [initial === null ? h.openGroup : initial, h.noop],
}));

import { SlamModal } from './SlamModal';

type El = { type?: unknown; props?: { children?: unknown; onPress?: () => void } };
function press(tree: unknown, label: string) {
  const text = (n: unknown): string => Array.isArray(n) ? n.map(text).join('') : typeof n === 'string' ? n : (n as El)?.props ? text((n as El).props!.children) : '';
  const find = (n: unknown): El | undefined => {
    if (Array.isArray(n)) { for (const x of n) { const f = find(x); if (f) return f; } return undefined; }
    const el = n as El;
    if (!el?.props) return undefined;
    return el.type === 'Tappable' && text(el.props.children) === label ? el : find(el.props.children);
  };
  const b = find(tree);
  expect(b, `버튼 '${label}'`).toBeDefined();
  b!.props!.onPress!();
}
const flush = () => new Promise((r) => setTimeout(r, 0));

const CASES = [
  ['경로 주행 · Navigation', '일정 시작순찰 모드: 끝 지점 → 첫 지점', true],
  ['경로 주행 · Navigation', '기지 복귀순찰 모드: 첫 지점 → 끝 지점', true],
  ['맵핑 · Mapping', 'Start', false],
  ['경로 지정 · Annotate', 'Start', false],
] as const;

describe('SLAM 팝오버 — 거절된 명령은 로봇을 바꾸지 않는다', () => {
  beforeEach(() => { h.external.mockClear(); h.motion.mockClear(); h.gait = 1; h.annotationMode = true; });

  it.each(CASES)('%s › %s 거절 → 외부 제어·보행 그대로', async (group, label) => {
    h.accept = false; h.openGroup = group;
    press(SlamModal({ onClose: () => {} }), label);
    await flush();
    expect(h.external).not.toHaveBeenCalled();
    expect(h.motion).not.toHaveBeenCalled();
  });

  it.each(CASES)('%s › %s 성공 → 조종 주체를 바꾸고 서 있으면 걷는다', async (group, label, ext) => {
    h.accept = true; h.openGroup = group;
    press(SlamModal({ onClose: () => {} }), label);
    await flush();
    expect(h.external).toHaveBeenCalledWith('robot', ext);
    expect(h.motion).toHaveBeenCalledWith('walk', true);
  });

  it('경로 주행 단추의 글은 로봇이 가는 쪽과 같다', () => {
    h.openGroup = CASES[0][0]; h.paths = [];
    const tree = SlamModal({ onClose: () => {} });
    press(tree, '일정 시작순찰 모드: 끝 지점 → 첫 지점');
    press(tree, '기지 복귀순찰 모드: 첫 지점 → 끝 지점');
    expect(h.paths).toEqual(['/api/route/start', '/api/route/return']);
  });

  it('회신이 오는 사이 앉았으면 걷기를 보내지 않는다', async () => {
    h.accept = true; h.openGroup = CASES[0][0];
    const tree = SlamModal({ onClose: () => {} });
    h.gait = 0;
    press(tree, CASES[0][1]);
    await flush();
    expect(h.motion).not.toHaveBeenCalled();
  });
});

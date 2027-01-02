import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, press } from '@/testing/miniReact';

const h = vi.hoisted(() => ({ calcDoorPose: vi.fn(), calcDoorHandlePose: vi.fn() }));
vi.mock('react-native', () => ({
  View: 'View', Text: 'Text', Pressable: 'Pressable', Modal: 'Modal', Platform: { OS: 'web', select: () => undefined },
  StyleSheet: { create: (s: unknown) => s }, PanResponder: { create: (cfg: unknown) => ({ panHandlers: cfg }) },
}));
vi.mock('@/components/ui/overlays', () => ({ MODAL_ORIENTATIONS: [] }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/CameraView', () => ({ CameraView: 'CameraView' }));
vi.mock('@/lib/useArmAvailable', () => ({ useArmAvailable: () => true }));
vi.mock('@/hooks/useArmHold', () => ({ useArmHold: () => ({ hold: {}, error: '' }) }));
vi.mock('@/lib/armManual', () => ({ manualCommands: {}, sendArmManual: {} }));
vi.mock('@/lib/vision', () => ({ visionRequest: h }));
vi.mock('@/lib/connection', () => ({ connection: { sendMotion: vi.fn() } }));
vi.mock('@/lib/rest', () => ({ actions: { visionProgram: async () => {} }, VISION_PROGRAM: {} }));
vi.mock('@/lib/arm', () => ({ arm: { doorDetect: async () => {} }, ARM_MISSION: {} }));
vi.mock('@/components/DoneToast', () => ({ notify: vi.fn() }));
vi.mock('@/store/robot', () => ({ useRobot: () => 'robot' }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: () => undefined }));
vi.mock('@/store/deviceToggles', () => ({ useDeviceToggles: (pick: (s: object) => unknown) => pick({ doorHandleType: 1, doorHingeSide: 1, doorOpenType: 1 }) }));

import { ArmDoorPanel } from './ArmDoorPanel';

type Any = any;

function aim(step: string, w: number, hgt: number, dx: number, dy: number) {
  const m = mount(() => ArmDoorPanel({}));
  findAll(m.tree, (e) => !!e.props.onLayout)[0].props.onLayout({ nativeEvent: { layout: { width: w, height: hgt } } });
  press(m.tree, step);
  m.update();
  const cross = () => findAll(m.tree, (e) => !!e.props.onConfirm)[0] as Any;
  const drawn = () => { const x = cross(); return (mount(() => x.type(x.props)).tree as Any).props; };
  const p = drawn();
  p.onPanResponderGrant();
  p.onPanResponderMove({}, { dx, dy });
  m.update();
  const s = drawn().style;
  const fit = findAll(m.tree, (e) => e.type === 'CameraView')[0].props.fit;
  const scale = (fit === 'contain' ? Math.min : Math.max)(w / 16, hgt / 9);
  const seen = {
    x: (s.left + s.width / 2 - w / 2) / (16 * scale) + 0.5,
    y: (s.top + s.height / 2 - hgt / 2) / (9 * scale) + 0.5,
    size: s.width / (16 * scale),
  };
  cross().props.onConfirm();
  return seen;
}

describe('문 열기 — 화면에서 맞춘 자리와 로봇에 보내는 자리', () => {
  beforeEach(() => vi.clearAllMocks());

  it.each([
    ['태블릿 1280×800', 1256, 608], ['폰 780×360', 756, 176], ['노트북 창 1440×900', 1416, 708], ['세로로 긴 창', 600, 700], ['16:9', 1280, 720],
  ])('%s: 십자가 얹힌 영상 위의 그 자리가 나간다', (_name, w, hgt) => {
    for (const [step, sent] of [['문 중심 지정', h.calcDoorPose], ['손잡이 지정', h.calcDoorHandlePose]] as const) {
      for (const [dx, dy] of [[0, 0], [90, -60], [-40, 30], [5000, 5000], [-5000, -5000]]) {
        const seen = aim(step, w, hgt, dx, dy);
        const [x, y, r] = sent.mock.lastCall!;
        expect(x).toBeCloseTo(seen.x, 6);
        expect(y).toBeCloseTo(seen.y, 6);
        expect(r).toBeCloseTo((seen.size * 1920) / 2500, 6);
      }
    }
  });
});

import { beforeEach, describe, expect, it, vi } from 'vitest';
import { button, findAll, flush, mount, press, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  conn: 'connected', readOk: true, dock: { offset_x: 0.133, offset_y: 0, count_req: 300, count_try: 10 },
  setDock: vi.fn(async (_ip: string, _v: unknown) => {}), setPayload: vi.fn(async (_ip: string, _v: unknown) => {}),
}));
const robot = () => ({ ip: 'robot', conn: h.conn });
vi.mock('@/store/robot', () => ({ useRobot: Object.assign((f: (s: unknown) => unknown) => f(robot()), { getState: () => robot() }) }));
vi.mock('@/lib/rest', () => ({
  rest: {
    getDockParams: async () => { if (!h.readOk) throw new Error('끊김'); return h.dock; },
    payload: async () => { if (!h.readOk) throw new Error('끊김'); return { slots: [{ id: 0, name: 'CUSTOM1', mass_kg: 2, center_of_mass: { x_m: 0, y_m: 0, z_m: 0.1 } }] }; },
  },
  actions: { setDockParams: h.setDock, setPayloadSlots: h.setPayload },
}));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {}, fonts: {} }) }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', TextInput: 'TextInput', ScrollView: 'ScrollView', Platform: { OS: 'web' }, StyleSheet: { create: (s: unknown) => s }, useWindowDimensions: () => ({ width: 1280, height: 800 }) }));
vi.mock('./common', () => ({ H2: 'H2', Desc: 'Desc', EditField: 'EditField', SBtn: 'SBtn', Group: 'Group', S: {}, useLegible: () => false }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/PayloadPreview3D', () => ({ PayloadPreview3D: 'PayloadPreview3D' }));
vi.mock('@/components/ui/ConfirmModal', () => ({ ConfirmModal: 'ConfirmModal' }));
vi.mock('@/components/ui/overlays', () => ({ Modal: 'Modal' }));
vi.mock('@/store/capability', () => ({ useFeatures: (f: (s: unknown) => unknown) => f({ features: null }) }));
vi.mock('@/components/ui/controls', () => ({ inputVFix: {} }));
vi.mock('@/store/settings', () => ({ useSettings: (f: (s: unknown) => unknown) => f({ accessLevel: 1 }) }));
vi.mock('./RobotTfSection', () => ({ RobotTfSection: 'RobotTfSection', readLivoxModels: async () => ({}) }));

import { DynamicsPanel } from './DynamicsPanel';
import { PayloadPanel } from './PayloadPanel';

const settle = async (m: ReturnType<typeof mount>) => { await flush(); m.update(); };

describe('도킹 보정', () => {
  beforeEach(() => { h.conn = 'connected'; h.readOk = true; h.setDock.mockClear(); });
  const open = () => mount(() => { const e = DynamicsPanel() as unknown as { type: (p: unknown) => unknown; props: unknown }; return e.type(e.props); });
  const field = (tree: unknown, label: string) => findAll(tree, (e) => e.type === 'EditField' && e.props.label === label)[0].props;
  const offX = (tree: unknown) => field(tree, 'Offset X (m)');

  it('연결 전에 열면 [적용]이 막히고, 연결되면 다시 읽어 풀린다', async () => {
    h.conn = 'disconnected'; h.readOk = false;
    const m = open(); await settle(m);
    expect(button(m.tree, '적용').props.disabled).toBe(true);
    h.conn = 'connected'; h.readOk = true;
    m.update(); await settle(m);
    expect(offX(m.tree).value).toBe('0.133');
    expect(button(m.tree, '적용').props.disabled).toBe(false);
  });
  it('한 칸을 지우거나 숫자가 아니면 막고, 고치면 그 값 그대로 보낸다', async () => {
    const m = open(); await settle(m);
    for (const bad of ['', '-', '0.1a']) {
      offX(m.tree).onChangeText(bad); m.update();
      expect(button(m.tree, '적용').props.disabled, bad).toBe(true);
    }
    offX(m.tree).onChangeText('0.12'); m.update();
    await press(m.tree, '적용'); m.update();
    expect(h.setDock).toHaveBeenCalledWith('robot', { offset_x: 0.12, offset_y: 0, count_req: 300, count_try: 10 });
    expect(text(m.tree)).toContain('적용됨 (로봇 값으로 재확인)');
  });
  it('저장은 됐는데 다시 읽기에 실패하면 재확인이라고 하지 않고 친 값도 남긴다', async () => {
    const m = open(); await settle(m);
    offX(m.tree).onChangeText('0.12'); m.update();
    h.readOk = false;
    await press(m.tree, '적용'); m.update();
    expect(text(m.tree)).toContain('적용됨 — 로봇 값을 다시 읽지 못했습니다');
    expect(offX(m.tree).value).toBe('0.12');
  });
});

describe('페이로드 보정', () => {
  beforeEach(() => { h.conn = 'connected'; h.readOk = true; h.setPayload.mockClear(); });
  it('저장 뒤 다시 읽기에 실패하면 재확인이라고 하지 않고 목록도 비우지 않는다', async () => {
    const m = mount(PayloadPanel); await settle(m);
    press(m.tree, '페이로드 저장'); m.update();
    h.readOk = false;
    findAll(m.tree, (e) => e.type === 'ConfirmModal')[0].props.onConfirm();
    await settle(m);
    expect(h.setPayload).toHaveBeenCalledTimes(1);
    expect(text(m.tree)).toContain('적용됨 — 로봇 값을 다시 읽지 못했습니다');
    expect(button(m.tree, '페이로드 저장').props.disabled).toBe(false);
  });
});

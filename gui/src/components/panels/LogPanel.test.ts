import { beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, flush, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  conn: 'connected', colors: new Proxy({}, { get: () => '#000000' }),
  waits: new Map<string, (v: unknown) => void>(),
  later(key: string) { return new Promise((r) => { this.waits.set(key, r); }); },
}));
const robot = () => ({ ip: 'robot', conn: h.conn, logSeq: 0 });
vi.mock('@/store/robot', () => ({ useRobot: Object.assign((f: (s: unknown) => unknown) => f(robot()), { getState: () => robot() }), getLiveLogs: () => [] }));
vi.mock('@/lib/rest', () => ({
  rest: {
    systemlogList: async () => ({ files: ['20261221/a', '20261222/a'].map((path) => ({ path, size: 1 })) }),
    blackboxList: async () => ({ files: [] }),
    systemlogByDate: (_ip: string, d: string) => h.later(d),
  },
  actions: {}, restErrorText: (e: Error) => e.message,
}));
vi.mock('@/lib/bbLibrary', () => ({
  libSupported: true, libPut: async () => {}, libRemove: async () => {},
  libList: async () => ['20261221', '20261222'].map((date) => ({ serial: 'S1', date, session: '10_00_00', name: `${date}.zip` })),
  libRead: (e: { date: string }) => h.later(e.date),
}));
vi.mock('@/lib/blackbox', () => ({ parseBlackboxZip: (zip: unknown) => ({ zip }) }));
vi.mock('react-native', () => ({ View: 'View', Text: 'Text', ScrollView: 'ScrollView', FlatList: 'FlatList', TextInput: 'TextInput', ActivityIndicator: 'ActivityIndicator', Pressable: 'Pressable', Modal: 'RNModal', Platform: { OS: 'web' }, StyleSheet: { create: (s: unknown) => s, absoluteFill: {} } }));
vi.mock('react-native-reanimated', () => ({ default: { View: 'AView' }, FadeIn: { duration: () => ({}) } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: h.colors, fonts: {}, radius: {} }) }));
vi.mock('@/components/ui/overlays', () => ({ MODAL_ORIENTATIONS: [], Modal: 'Modal' }));
vi.mock('@/components/Icon', () => ({ Icon: 'Icon' }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/lib/spectating', () => ({ useNotMine: () => false }));
vi.mock('@/lib/layout', () => ({ useCompactH: () => false }));
vi.mock('@/lib/download', () => ({}));
vi.mock('@/lib/pickDocument', () => ({}));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/store/logSave', () => ({ logSaveCanShare: false, useLogSave: Object.assign(() => '', { use: () => [null, () => {}], setter: () => () => {}, useScreen: () => {} }) }));
vi.mock('@/components/BlackBoxPlayer', () => ({ BlackBoxPlayer: 'BlackBoxPlayer' }));
vi.mock('@/components/SysLogPlayer', () => ({ SysLogPlayer: 'SysLogPlayer' }));
vi.mock('@/components/ui/controls', () => ({ inputVFix: {} }));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));

import { LogPanel } from './LogPanel';

const settle = async (m: ReturnType<typeof mount>) => { for (let i = 0; i < 4; i++) { await flush(); m.update(); } };
const date = (tree: unknown) => findAll(tree, (e) => e.props.label === 'DATE' && !!e.props.onPick)[0].props;
const tap = (tree: unknown, label: string) => findAll(tree, (e) => !!e.props.onPress && JSON.stringify(e.props.children ?? '').includes(label)).pop()!.props.onPress();
const line = (d: string) => [{ ts: d, level: 'INFO', process: 'Motion', msg: `log ${d}` }];

describe('LogPanel — 마지막에 고른 것만 보인다', () => {
  beforeEach(() => { h.waits.clear(); });

  it('시스템 로그: 앞 날짜의 답이 늦게 와도 새 날짜 밑에 남지 않는다', async () => {
    h.conn = 'connected';
    const m = mount(() => LogPanel({})); await settle(m);
    tap(m.tree, '시스템 로그'); await settle(m);
    h.waits.get('20261222')!(line('20261222')); await settle(m);
    date(m.tree).onPick('20261221'); await settle(m);
    const slow = h.waits.get('20261221')!;
    date(m.tree).onPick('20261222'); await settle(m);
    h.waits.get('20261222')!(line('20261222')); await settle(m);
    slow(line('20261221')); await settle(m);
    expect(date(m.tree).value).toBe('20261222');
    const list = findAll(m.tree, (e) => e.type === 'FlatList')[0].props.data as { msg: string }[];
    expect(list.map((l) => l.msg)).toEqual(['log 20261222']);
  });

  it('보관함: 앞 세션이 늦게 열려도 새로 고른 세션을 덮지 않는다', async () => {
    h.conn = 'disconnected';
    const m = mount(() => LogPanel({})); await settle(m);
    const slow = h.waits.get('20261222')!;
    date(m.tree).onPick('20261221'); await settle(m);
    h.waits.get('20261221')!('zip21'); await settle(m);
    slow('zip22'); await settle(m);
    expect(date(m.tree).value).toBe('20261221');
    expect(findAll(m.tree, (e) => e.type === 'BlackBoxPlayer')[0].props.preloaded).toEqual({ zip: 'zip21' });
  });
});

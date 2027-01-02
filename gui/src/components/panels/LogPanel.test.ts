import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, flush, mount } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  conn: 'connected', colors: new Proxy({}, { get: () => '#000000' }),
  waits: new Map<string, (v: unknown) => void>(),
  later(key: string) { return new Promise((r) => { this.waits.set(key, r); }); },
  bb: [] as string[],
  save: (): object => ({}),
  notes: [] as unknown[][],
}));
const robot = () => ({ ip: 'robot', conn: h.conn, logSeq: 0 });
vi.mock('@/store/robot', () => ({ useRobot: Object.assign((f: (s: unknown) => unknown) => f(robot()), { getState: () => robot() }), getLiveLogs: () => [] }));
vi.mock('@/lib/rest', () => ({
  rest: {
    systemlogList: async () => ({ files: ['20261221/a', '20261222/a'].map((path) => ({ path, size: 1 })) }),
    blackboxList: async () => ({ files: h.bb.map((path) => ({ path, size: 1 })) }),
    systemlogByDate: (_ip: string, d: string) => h.later(d),
  },
  actions: { blackboxSaveNow: async () => h.save() }, restErrorText: (e: Error) => e.message,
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
vi.mock('@/components/DoneToast', () => ({ notify: (...a: unknown[]) => { h.notes.push(a); } }));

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

describe('LogPanel — [지금 저장]은 로봇이 세션을 다 쓴 뒤에 연다', () => {
  const D = '20261228';
  const full = (s: string) => ['data.log', 'systemlog.log', 'meta.json'].map((f) => `${D}/${s}/${f}`);
  const player = (tree: unknown) => findAll(tree, (e) => e.type === 'BlackBoxPlayer')[0].props;
  const step = async (m: ReturnType<typeof mount>, ms = 0) => {
    await vi.advanceTimersByTimeAsync(ms); m.update(); await vi.advanceTimersByTimeAsync(0); m.update();
  };
  const saving = () => { h.bb = [...h.bb, `${D}/11_22_33/pcd.bin`]; return { basename: '11_22_33', status: 'ok' }; };
  const pick = (tree: unknown, sess: string) => findAll(tree, (e) => e.props.label === 'SESSION' && !!e.props.onPick)[0].props.onPick(sess);
  const sessions = (tree: unknown) => findAll(tree, (e) => e.props.label === 'SESSION' && !!e.props.onPick)[0].props.options;
  beforeEach(() => { vi.useFakeTimers(); h.conn = 'connected'; h.bb = full('10_00_00'); h.notes = []; });
  afterEach(() => { vi.useRealTimers(); });

  it('파일이 덜 생긴 동안에는 새 세션을 열지 않고, meta.json 까지 생기면 연다', async () => {
    h.save = saving;
    const m = mount(() => LogPanel({})); await step(m);
    expect(player(m.tree).session).toBe('10_00_00');
    tap(m.tree, '지금 저장'); await step(m, 1500);
    expect(player(m.tree).session).toBe('10_00_00');
    h.bb = [...h.bb, `${D}/11_22_33/data.log`]; await step(m, 1000);
    expect(player(m.tree).session).toBe('10_00_00');
    h.bb = [...h.bb, `${D}/11_22_33/systemlog.log`, `${D}/11_22_33/meta.json`]; await step(m, 1000);
    expect(player(m.tree).session).toBe('11_22_33');
  });

  it('이미 이어 쓰는 상자에 적혔으면 그 세션을 바로 열고 경고하지 않는다', async () => {
    h.save = () => ({ basename: '09_00_00', status: 'ok' }); h.bb = [...full('09_00_00'), ...full('10_00_00')];
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 600);
    expect(player(m.tree).session).toBe('09_00_00');
    await step(m, 30000);
    expect(h.notes).toEqual([]);
  });

  it('다른 날짜에 같은 시각 이름의 세션이 있어도 방금 저장한 날짜의 것을 연다', async () => {
    const old = '20261227/11_22_33/meta.json';
    h.save = () => ({ date: D, ...saving() }); h.bb = [old, ...full('10_00_00')];
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 1500);
    expect(player(m.tree).session).toBe('10_00_00');
    h.bb = [...h.bb, `${D}/11_22_33/data.log`, `${D}/11_22_33/meta.json`]; await step(m, 1000);
    expect(player(m.tree)).toMatchObject({ date: D, session: '11_22_33' });
  });

  it('날짜를 안 주는 옛 로봇이면 같은 이름 가운데 가장 최근 날짜를 연다', async () => {
    h.save = () => ({ basename: '11_22_33', status: 'ok' });
    h.bb = [`${D}/11_22_33/meta.json`, '20261227/11_22_33/meta.json', ...full('10_00_00')];
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 600);
    expect(player(m.tree)).toMatchObject({ date: D, session: '11_22_33' });
  });

  it('로봇이 끝내 못 쓰면 기다리다 그만두고, 열 수 있는 세션을 그대로 둔다', async () => {
    h.save = saving;
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 30000);
    expect(player(m.tree).session).toBe('10_00_00');
    expect(findAll(m.tree, (e) => e.props.children === '지금 저장').length).toBe(1);
    expect(h.notes.map((n) => n[1])).toEqual(['warn']);
  });

  it('기다리는 동안 다른 세션을 고르면 그 세션을 그대로 두고 목록만 새로 읽는다', async () => {
    h.save = saving; h.bb = [...full('09_00_00'), ...full('10_00_00')];
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 600);
    pick(m.tree, '09_00_00'); await step(m);
    h.bb = [...h.bb, ...full('11_22_33')]; await step(m, 1000);
    expect(player(m.tree).session).toBe('09_00_00');
    expect(sessions(m.tree)).toContain('11_22_33');
    expect(h.notes).toEqual([]);
  });

  it('기다리는 동안 다른 세션을 골랐고 로봇이 끝내 못 쓰면 고른 세션은 두고 알리기만 한다', async () => {
    h.save = saving; h.bb = [...full('09_00_00'), ...full('10_00_00')];
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 600);
    pick(m.tree, '09_00_00'); await step(m, 30000);
    expect(player(m.tree).session).toBe('09_00_00');
    expect(h.notes.map((n) => n[1])).toEqual(['warn']);
  });

  it('세션 이름을 안 돌려주는 로봇은 목록을 다시 읽어 맨 위의 다 쓰인 세션을 연다', async () => {
    h.save = () => { h.bb = [...h.bb, ...full('11_22_33'), `${D}/11_22_40/pcd.bin`]; return {}; };
    const m = mount(() => LogPanel({})); await step(m);
    tap(m.tree, '지금 저장'); await step(m, 30000);
    expect(player(m.tree).session).toBe('11_22_33');
  });
});

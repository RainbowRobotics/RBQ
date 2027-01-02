import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { findAll, mount, text } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])),
  status: undefined as number | undefined, standing: undefined as boolean | undefined, sent: [] as string[],
}));
vi.mock('react-native', () => ({
  ...h.stub('View', 'Text', 'Pressable'), StyleSheet: { create: (s: unknown) => s },
  Animated: { View: 'View', Value: class { interpolate() {} setValue() {} stopAnimation() {} }, timing: () => ({ start() {} }) },
}));
vi.mock('react-native-svg', () => ({ default: 'Svg', ...h.stub('Line', 'Rect') }));
vi.mock('@/theme', () => ({ useTheme: () => ({ radius: {}, fonts: {} }) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f({ robot: h.standing === undefined ? undefined : { isStanding: h.standing } }) }));
vi.mock('@/store/robot', () => {
  const state = () => ({ robot: { docking_status: h.status, gait_id: h.standing === false ? 0 : 1 } });
  return { useRobot: Object.assign((f: (s: unknown) => unknown) => f(state()), { getState: state, subscribe: () => () => {} }) };
});
vi.mock('@/store/visionToggles', () => ({ useVisionToggles: () => false }));
vi.mock('@/lib/connection', () => ({ connection: { sendMotion: (n: string) => { h.sent.push(n); } } }));

import { DockView } from './DockView';
import { useDockView } from '@/store/dockView';

type El = ReturnType<typeof findAll>[number];
const surface = (e: El): El['props'] => (e.props.onPressIn ? e.props : surface(mount(() => (e.type as (p: unknown) => unknown)(e.props)).tree as El));

const BUTTONS = ['도킹 중단', '도킹 해제', '도킹 재개', '일으켜 세우기'];
const open = (status: number | undefined, standing: boolean | undefined) => {
  h.status = status; h.standing = standing;
  const m = mount(() => DockView());
  const hold = () => findAll(m.tree, (e) => !!e.props.label)[0];
  return {
    update: () => m.update(), hold,
    shown: () => { const all = `${text(m.tree)} ${hold()?.props.label ?? ''}`; return BUTTONS.filter((b) => all.includes(b)); },
    text: () => text(m.tree),
  };
};

beforeEach(() => { h.sent = []; vi.useFakeTimers(); useDockView.setState({ open: true, paused: false, dockedAt: null }); });
afterEach(() => { vi.useRealTimers(); });

describe('도킹 화면의 주 버튼', () => {
  it.each([
    ['중단된 뒤', -5], ['마커를 못 찾은 뒤', -2], ['마커가 너무 먼 뒤', -3], ['재시도를 모두 쓴 뒤', -4], ['도킹 전·끝난 뒤', 0],
  ])('%s(%i) 로봇이 앉아 있으면 [일으켜 세우기] — 앉은 로봇은 도킹 시작을 안 받는다', (_name, status) => {
    expect(open(status, false).shown()).toEqual(['일으켜 세우기']);
  });
  it.each([-5, -2, -3, 0])('%i 이고 서 있으면 [도킹 재개]', (status) => {
    expect(open(status, true).shown()).toEqual(['도킹 재개']);
  });
  it('로봇 상태가 안 오면 전처럼 [도킹 재개]', () => {
    expect(open(-5, undefined).shown()).toEqual(['도킹 재개']);
  });
  it.each([
    [1, true, '도킹 중단'], [4, true, '도킹 중단'], [4, false, '도킹 중단'], [-1, false, '도킹 중단'], [-1, true, '도킹 중단'],
    [5, false, '도킹 해제'], [6, false, '도킹 해제'], [7, false, '도킹 해제'],
  ])('도는 중·끝난 상태(%i, 서 있음 %s)는 그대로 [%s]', (status, standing, label) => {
    expect(open(status, standing).shown()).toEqual([label]);
  });

  it('일으키는 동안 [도킹 재개]로 바뀌지 않는다 — 로봇은 몸을 세우기 시작하자마자 서 있다고 알린다', () => {
    const d = open(-5, false);
    surface(d.hold()).onPressIn();
    vi.advanceTimersByTime(800);
    expect(h.sent).toEqual(['stand']);
    h.standing = true; d.update();
    expect(d.shown()).toEqual(['일으켜 세우기']);
    vi.advanceTimersByTime(2000);
    expect(useDockView.getState().open).toBe(false);
  });

  it('[도킹 재개]는 길게 눌러야 나간다 — 나가면 로봇이 곧바로 걷는다. 왜 안 되는지는 단추에 적혀 있다', () => {
    const d = open(-5, true);
    expect(d.hold()?.props).toMatchObject({ label: '도킹 재개', sub: '길게 누르면 로봇이 걷기 시작합니다' });
    const s = surface(d.hold());
    s.onPressIn(); vi.advanceTimersByTime(300); s.onPressOut(); vi.advanceTimersByTime(2000);
    expect(h.sent).toEqual([]);
    s.onPressIn(); vi.advanceTimersByTime(800); s.onPressOut(); vi.advanceTimersByTime(2000);
    expect(h.sent).toEqual(['dock']);
    expect(useDockView.getState().open).toBe(true);
  });
});

describe('[도킹 중단] 아래 글 — 누르면 로봇이 무엇을 하나', () => {
  it.each([
    ['다가가는 중', 1, true, '로봇이 그 자리에 섭니다'],
    ['다가가는 중', 3, true, '로봇이 그 자리에 섭니다'],
    ['앉는 중, 또는 재시도를 모두 쓰고 걸어 나오는 중(그때는 그 자리에 선다)', 4, true, '앉는 중이면 끝까지 앉습니다'],
    ['다 앉아 접점을 보는 중(앉은 채 끝난다)', 4, false, '앉는 중이면 끝까지 앉습니다'],
    ['스스로 다시 시도하려고 일어서는 중', -1, false, '다시 시도하지 않고 그 자리에 섭니다'],
  ])('%s(%i)', (_name, status, standing, sub) => {
    expect(open(status, standing).text()).toContain(sub);
  });
});

it('스스로 다시 시도하는 동안에도 [도킹 중단]은 한 번에 서기를 보낸다 — 새로 도킹을 시키지 않는다', () => {
  findAll(mount(() => { h.status = -1; h.standing = false; return DockView(); }).tree, (e) => !!e.props.onPress)[0].props.onPress();
  expect(h.sent).toEqual(['stand']);
});

describe('단추 안내 글의 크기', () => {
  const noteSize = (height: number, status: number, note: string) => {
    h.status = status; h.standing = true;
    const m = mount(() => DockView());
    (m.tree as El).props.onLayout({ nativeEvent: { layout: { width: 800, height } } });
    m.update();
    const hold = findAll(m.tree, (e) => !!e.props.label)[0];
    const tree = hold ? surfaceTree(hold) : m.tree;
    return findAll(tree, (e) => e.type === 'Text' && text(e) === note)[0].props.style.fontSize;
  };
  const surfaceTree = (e: El): unknown => (e.props.children instanceof Function ? e.props.children(false)
    : surfaceTree(mount(() => (e.type as (p: unknown) => unknown)(e.props)).tree as El));
  it.each([
    ['폰 가로', 304, 11], ['작은 태블릿', 544, 11], ['태블릿', 744, 14],
  ])('%s(뷰포트 %i)', (_name, height, size) => {
    expect(noteSize(height, -5, '길게 누르면 로봇이 걷기 시작합니다')).toBe(size);
    expect(noteSize(height, 1, '로봇이 그 자리에 섭니다')).toBe(size);
  });
});

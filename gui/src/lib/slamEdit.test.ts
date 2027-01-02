import { beforeEach, expect, it, vi } from 'vitest';

type Node = { id: string; type: string; name: string; pos: number[]; yaw: number; linked: string[] };
const h = vi.hoisted(() => ({ nodes: [] as Node[] }));
const nodeId = (n: number) => `N_${String(n).padStart(4, '0')}`;

vi.mock('./slamnav', async () => {
  const useSlamnav = (await import('zustand')).create(() => ({ state: undefined as unknown, topo: undefined as unknown }));
  const slamCmd = async (path: string, b: any = {}, onOk?: (r: unknown) => void) => {
    let id = '';
    if (path === '/api/annot/node/add') {
      id = nodeId(Math.max(-1, ...h.nodes.map((n) => Number(n.id.slice(2)))) + 1);
      h.nodes = [...h.nodes, { id, type: b.type, name: '', pos: [b.x, b.y, b.z], yaw: b.yaw, linked: [] }];
    } else if (path === '/api/annot/node/delete') {
      if (!h.nodes.some((n) => n.id === b.id)) return false;
      h.nodes = h.nodes.filter((n) => n.id !== b.id).map((n) => ({ ...n, linked: n.linked.filter((l) => l !== b.id) }));
    } else if (path === '/api/annot/link') {
      const add = (n: Node, to: string) => (n.linked.includes(to) ? n : { ...n, linked: [...n.linked, to] });
      h.nodes = h.nodes.map((n) => (n.id === b.from ? add(n, b.to) : n.id === b.to && b.bidirectional ? add(n, b.from) : n));
    }
    useSlamnav.setState({ topo: h.nodes });
    onOk?.({ id });
    return true;
  };
  return { useSlamnav, slamCmd, slamStart: async () => true };
});
vi.mock('./rest', () => ({ actions: {} }));
vi.mock('./connection', () => ({ connection: {} }));
vi.mock('@/components/DoneToast', () => ({ notify: () => {} }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({}) } }));
vi.mock('@/store/robots', async () => ({ SIM_SERIAL: 'sim', useRobots: (await import('zustand')).create(() => ({ currentSerial: 'A' })) }));

import { useRobots } from '@/store/robots';
import { useSlamnav } from './slamnav';
import { setSlamTool, slamDeleteNode, slamTapMap, slamTapNode, slamUndo, useSlamEdit } from './slamEdit';

const slam = useSlamnav as unknown as { setState(s: object): void };
const show = (dir: string, version: number, topoVersion = 1) => slam.setState({ topo: h.nodes, state: {
  mode: 'ANNOTATION', map: { dir, version, topoVersion }, pose: { yaw: 0 }, robot: { size: { z: [0, 0] } } } });
const load = (dir: string, count: number, version = 1) => {
  h.nodes = Array.from({ length: count }, (_, i) => ({ id: nodeId(i), type: 'ROUTE', name: '', pos: [i, 0, 0], yaw: 0, linked: [] }));
  show(dir, version);
};
const drop = () => slam.setState({ state: undefined, topo: undefined });
const ids = () => h.nodes.map((n) => n.id);

beforeEach(async () => {
  useRobots.setState({ currentSerial: 'A' });
  drop();
  load('/maps_3d/site', 3);
  useSlamEdit.setState({ undo: [], anchor: undefined });
  setSlamTool('edit');
  await slamTapMap(5, 5, 0, null);
  expect(ids()).toEqual(['N_0000', 'N_0001', 'N_0002', 'N_0003']);
  setSlamTool('view');
});

it.each([
  ['로봇을 바꾸면(지도 폴더 이름이 같아도)', () => { useRobots.setState({ currentSerial: 'B' }); drop(); load('/maps_3d/site', 6); }],
  ['같은 로봇에서 지도를 바꾸면', () => load('/maps_3d/other', 6, 2)],
])('%s 앞 지도의 편집을 되돌리거나 앞 지도의 노드와 잇지 않는다', async (_n, change) => {
  change();
  setSlamTool('edit');
  expect(useSlamEdit.getState().undo).toHaveLength(0);
  await slamUndo();
  expect(ids()).toHaveLength(6);
  await slamTapMap(50, 50, 0, null);
  expect(h.nodes.at(-1)).toMatchObject({ id: 'N_0006', linked: [] });
});

it('같은 지도를 저장 없이 다시 읽으면(Reload) 되돌리기만 비운다 — 이미 버려진 편집이다', async () => {
  setSlamTool('edit');
  await slamDeleteNode('N_0001');
  slamTapNode('N_0002');
  load('/maps_3d/site', 3, 2);
  await slamUndo();
  expect(ids()).toEqual(['N_0000', 'N_0001', 'N_0002']);
  await slamTapMap(5, 5, 0, null);
  expect(h.nodes.at(-1)).toMatchObject({ id: 'N_0003', linked: ['N_0002'] });
});

it('끊긴 사이 로봇이 다시 켜졌으면 지도와 지도 번호가 같아도 되돌리기를 비운다 — 저장 안 한 편집은 사라졌다', async () => {
  setSlamTool('edit');
  await slamDeleteNode('N_0001');
  show('/maps_3d/site', 1, 3);
  show('/maps_3d/site', 1, 2);
  expect(useSlamEdit.getState().undo).not.toHaveLength(0);
  drop();
  load('/maps_3d/site', 3);
  await slamUndo();
  expect(ids()).toEqual(['N_0000', 'N_0001', 'N_0002']);
});

it('잠깐 끊겼다 같은 지도로 돌아오면 이어서 되돌린다 — 저장 전 편집은 로봇에 남아 있다', async () => {
  drop();
  show('/maps_3d/site', 1);
  setSlamTool('edit');
  await slamUndo();
  expect(ids()).toEqual(['N_0000', 'N_0001', 'N_0002']);
});

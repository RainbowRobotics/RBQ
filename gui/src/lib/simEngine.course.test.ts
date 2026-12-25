import { beforeEach, describe, expect, it, vi } from 'vitest';

vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ robot: null, applyRobot: () => {} }) } }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: { getState: () => ({ robot: null, applyRobotState: () => {} }) } }));
vi.mock('@/lib/rest', () => ({ walkPercentToSi: (w: { max_speed: number; body_height: number }) => w }));

import { simEngine } from './simEngine';
import { LEVELS } from './simCourse';
import { SIM_SPEED_CAP } from './simGame';
import { useSimProgress, selectRecords } from '@/store/simProgress';

const lv = LEVELS[0];
const sent: { t: string; seq?: number; mps?: number }[] = [];
let seq = 0;
const pose = (simT: number, p: { x: number; y: number; z?: number }, s = seq) => simEngine.onMessage(JSON.stringify({
  t: 'pose', simT, seq: s, joints: new Array(12).fill(0), rpy: [0, 0, 0], xyz: [p.x, p.y, p.z ?? 0.5], gait: 'RL_TROT',
  vel: [0, 0, 0], torque: new Array(12).fill(0), rtf: 1, sps: 500,
}));
const finish = (t0: number) => {
  lv.gates.forEach((g, i) => pose(t0 + i + 1, { x: g.x, y: g.y, z: g.z + 0.5 }));
  pose(t0 + lv.gates.length + 1, { x: lv.goal.x, y: lv.goal.y, z: lv.goal.z + 0.5 });
};
const course = () => simEngine.debug().course;

describe('시뮬 코스 진행', () => {
  beforeEach(() => {
    useSimProgress.setState({ owner: 'anon', byOwner: {} });
    simEngine.attachHost((j) => { const m = JSON.parse(j); sent.push(m); if (m.seq != null) seq = m.seq; });
    for (const id of [lv.id, LEVELS[1].id, lv.id]) {
      simEngine.setMap(id);
      simEngine.onMessage(JSON.stringify({ t: 'ready', timestep: 0.002, nu: 12, map: id }));
    }
    simEngine.motion('ai_walk');
    sent.length = 0;
  });

  it('첫 조작 전에는 시간이 흐르지 않고 낙하도 세지 않는다', () => {
    pose(5, lv.spawn);
    for (const simT of [6, 7, 8]) pose(simT, { x: 50, y: 50, z: -3 });
    expect(course()).toMatchObject({ elapsed: 0, falls: 0 });
    expect(sent.some((m) => m.t === 'spawn')).toBe(true);
  });

  it('시간은 첫 조작부터의 시뮬 시간이고, 클리어하면 별과 함께 저장한다', () => {
    pose(100, lv.spawn);
    simEngine.setCommand(1, 0, 0);
    pose(101, lv.spawn);
    finish(101);
    expect(course().done).toBe(true);
    expect(course().elapsed).toBeCloseTo(lv.gates.length + 1, 3);
    expect(selectRecords(useSimProgress.getState())[lv.id]).toMatchObject({ bestMs: (lv.gates.length + 1) * 1000 });
  });

  it('리셋 뒤 늦게 도착한 옛 pose 는 게이트로 치지 않는다', () => {
    simEngine.setCommand(1, 0, 0);
    pose(1, lv.spawn);
    const old = seq;
    simEngine.reset();
    pose(2, { x: lv.gates[0].x, y: lv.gates[0].y, z: lv.gates[0].z + 0.5 }, old);
    expect(course().passed).toBe(0);
    pose(3, { x: lv.gates[0].x, y: lv.gates[0].y, z: lv.gates[0].z + 0.5 });
    expect(course().passed).toBe(1);
  });

  it('조작을 시작한 뒤 세 번 다시 하면 건너뛸 수 있고, 건너뛰면 다음 판으로 간다', () => {
    const attempt = (simT: number) => { simEngine.setCommand(1, 0, 0); pose(simT, lv.spawn); simEngine.reset(); };
    attempt(1); attempt(2);
    expect(course().canSkip).toBe(false);
    attempt(3);
    expect(course().canSkip).toBe(true);
    simEngine.skip();
    expect(simEngine.debug().map).toBe(LEVELS[1].id);
    expect(selectRecords(useSimProgress.getState())[lv.id]).toMatchObject({ skipped: true, stars: 0 });
  });

  it('로딩 중에 고른 판은 준비되면 그리로 간다 — 시뮬에 들어오자마자 지도에서 고르는 경우', () => {
    const ready = (map: string) => simEngine.onMessage(JSON.stringify({ t: 'ready', timestep: 0.002, nu: 12, map }));
    simEngine.setMap(LEVELS[1].id);
    sent.length = 0;
    simEngine.setMap(LEVELS[2].id);
    simEngine.setMap(LEVELS[3].id);
    expect(sent.filter((m) => m.t === 'map')).toEqual([]);
    ready(LEVELS[1].id);
    expect(sent.filter((m) => m.t === 'map')).toEqual([{ t: 'map', name: LEVELS[3].id }]);
    expect(simEngine.debug().map).toBe(LEVELS[3].id);
    ready(LEVELS[3].id);
    expect(sent.filter((m) => m.t === 'map')).toHaveLength(1);
  });

  it('허브에 다녀와 새 워커가 첫 판으로 떠도 하던 판으로 돌아가고, 지난 클리어 창은 남지 않는다', () => {
    simEngine.setMap(LEVELS[4].id);
    simEngine.onMessage(JSON.stringify({ t: 'ready', timestep: 0.002, nu: 12, map: LEVELS[4].id }));
    const detach = simEngine.attachHost(() => {});
    detach();
    expect(course().result).toBeNull();
    simEngine.attachHost((j) => sent.push(JSON.parse(j)));
    sent.length = 0;
    simEngine.onMessage(JSON.stringify({ t: 'ready', timestep: 0.002, nu: 12, map: lv.id }));
    expect(sent.filter((m) => m.t === 'map')).toEqual([{ t: 'map', name: LEVELS[4].id }]);
    expect(simEngine.debug().map).toBe(LEVELS[4].id);
  });

  it('최고 속도는 레벨 상한을 넘지 않는다', () => {
    simEngine.setMaxSpeed(2.5);
    expect(simEngine.debug().maxSpeed).toBe(SIM_SPEED_CAP);
    expect(sent.at(-1)).toMatchObject({ t: 'speed', mps: SIM_SPEED_CAP });
  });
});

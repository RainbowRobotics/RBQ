import type { PayloadRow } from './payload';

export type Mat4 = number[][];
export type LivoxModel = 'mid360' | 'mid360s';
export type RobotVersion = 'v12' | 'v3';
export type StackOpts = { version: RobotVersion };
export type BoxKey = 'comm' | 'gps' | 'hub' | 'pc';
export type StackBox = { key: BoxKey; z0: number; h: number; slot: string | null };

export const COMM_H = 0.0351;
export const PC_H = 0.0607;
export const STACK_FLOOR = 0.069;
export const STACK_FLOOR_PC = 0.0683;
export const DRAW_FLOOR = { front: 0.0615, plate: 0.0605 };
export const drawDrop = (boxes: StackBox[]) => (boxes[0]?.z0 ?? STACK_FLOOR) - DRAW_FLOOR.plate;
export const MID_DROP = 0.064;
export const OUSTER_CAGE_BASE = 0.005;
export const ESTOP_HALF = 0.0355;
export const ESTOP_PLATE_X = -0.2405;
export const STACK_X = -0.2995;
export const BOX_HALF: Record<'comm' | 'pc', [number, number]> = { comm: [0.0838, 0.0875], pc: [0.0873, 0.0927] };

const T = (r: number[][]): Mat4 => [...r, [0, 0, 0, 1]];
export const LIDAR_TF = {
  mid360: {
    front: T([[0.81915, 0, 0.57358, 0.37282], [0, 1, 0, 0], [-0.57358, 0, 0.81915, 0.12777]]),
    rear: T([[0.81915, 0, -0.57358, -0.341], [0, 1, 0, 0], [0.57358, 0, 0.81915, 0.16963]]),
  },
  mid360s: {
    front: T([[0, 0.81915, 0.57358, 0.37294], [-1, 0, 0, 0], [0, -0.57358, 0.81915, 0.13769]]),
    rear: T([[0, -0.81915, -0.57358, -0.34109], [1, 0, 0, 0], [0, -0.57358, 0.81915, 0.17578]]),
  },
  os1: T([[1, 0, 0, -0.3126], [0, 1, 0, -0.000033], [0, 0, 1, 0.13685]]),
} as const;
export const PTZ_MOUNT: [number, number, number] = [0.02, 0, 0.094];
export const OUSTER_ORIGIN_ABOVE_BASE = 0.03618;

export const REAR_LIDAR_SLOTS = ['LIDAR_LIVOX2', 'LIDAR_OUSTER'];

export function stackOf(rows: PayloadRow[], o: StackOpts): StackBox[] {
  const on = new Set(rows.filter((r) => r.enabled).map((r) => r.name));
  const want: { key: BoxKey; slot: string | null }[] = [];
  if (o.version === 'v12') want.push({ key: 'comm', slot: null });
  if (on.has('LTE_5G')) want.push({ key: 'comm', slot: 'LTE_5G' });
  if (on.has('GPS_MODULE')) want.push({ key: 'gps', slot: 'GPS_MODULE' });
  if (on.has('SWITCH_HUB')) want.push({ key: 'hub', slot: 'SWITCH_HUB' });
  if (on.has('UPC_OUTER')) want.push({ key: 'pc', slot: 'UPC_OUTER' });
  let z = want[0]?.key === 'pc' ? STACK_FLOOR_PC : STACK_FLOOR;
  return want.map((w) => {
    const h = w.key === 'pc' ? PC_H : COMM_H;
    const b = { ...w, z0: z, h };
    z += h;
    return b;
  });
}

export const stackTop = (boxes: StackBox[]) => (boxes.length ? boxes[boxes.length - 1].z0 + boxes[boxes.length - 1].h : null);

export const rearDz = (boxes: StackBox[]) => boxes.reduce((s, b) => s + b.h, 0) - COMM_H;

export type LidarKind = 'mid360' | 'mid360s' | 'os1';
export function lidarTf(kind: LidarKind, front: boolean, dz: number): Mat4 {
  const base = kind === 'os1' ? LIDAR_TF.os1 : LIDAR_TF[kind][front ? 'front' : 'rear'];
  const m = base.map((r) => [...r]);
  if (kind === 'os1' || !front) m[2][3] += dz;
  return m;
}

export function restack(rows: PayloadRow[], prev: StackBox[], next: StackBox[]): PayloadRow[] {
  const d = rearDz(next) - rearDz(prev);
  return rows.map((r) => {
    if (!r.enabled) return r;
    if (REAR_LIDAR_SLOTS.includes(r.name)) return Math.abs(d) > 1e-9 ? { ...r, z: round4(r.z + d) } : r;
    const b = next.find((x) => x.slot === r.name);
    if (!b) return r;
    const blank = Math.abs(r.x) < 1e-9 && Math.abs(r.y) < 1e-9;
    return { ...r, x: blank ? STACK_X : r.x, z: round4(b.z0 + b.h / 2) };
  });
}

export function defaultCom(r: PayloadRow, boxes: StackBox[]): [number, number, number] {
  if (REAR_LIDAR_SLOTS.includes(r.name)) return [r.defaultX, r.defaultY, r.defaultZ + rearDz(boxes)];
  const b = boxes.find((x) => x.slot === r.name);
  return b ? [r.defaultX, r.defaultY, b.z0 + b.h / 2] : [r.defaultX, r.defaultY, r.defaultZ];
}

const round4 = (v: number) => Math.round(v * 1e4) / 1e4;


export function mul(a: Mat4, b: Mat4): Mat4 {
  return a.map((r) => b[0].map((_, j) => r.reduce((s, v, k) => s + v * b[k][j], 0)));
}
export function invRigid(m: Mat4): Mat4 {
  const R = [0, 1, 2].map((i) => [0, 1, 2].map((j) => m[j][i]));
  const p = [0, 1, 2].map((i) => -(R[i][0] * m[0][3] + R[i][1] * m[1][3] + R[i][2] * m[2][3]));
  return [[...R[0], p[0]], [...R[1], p[1]], [...R[2], p[2]], [0, 0, 0, 1]];
}
const d2r = Math.PI / 180;
export function rz(deg: number): Mat4 {
  const c = Math.cos(deg * d2r), s = Math.sin(deg * d2r);
  return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
}

export function parseHalTf(s: string | undefined): Mat4 | null {
  if (s == null) return null;
  const v = s.split(',').map((x) => (x.trim() === '' ? NaN : Number(x)));
  if (v.length !== 6 || v.some((x) => !Number.isFinite(x))) return null;
  const [tx, ty, tz, a, b, c] = v;
  const [cx, sx, cy, sy, cz, sz] = [Math.cos(a * d2r), Math.sin(a * d2r), Math.cos(b * d2r), Math.sin(b * d2r), Math.cos(c * d2r), Math.sin(c * d2r)];
  return [
    [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx, tx],
    [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx, ty],
    [-sy, cy * sx, cy * cx, tz],
    [0, 0, 0, 1],
  ];
}

export function toHalTf(m: Mat4): string {
  const ry = Math.asin(Math.max(-1, Math.min(1, -m[2][0])));
  let rx: number, rzz: number;
  if (Math.abs(Math.cos(ry)) > 1e-9) { rx = Math.atan2(m[2][1], m[2][2]); rzz = Math.atan2(m[1][0], m[0][0]); }
  else { rx = 0; rzz = Math.atan2(-m[0][1], m[1][1]); }
  const f = (v: number) => { const s = v.toFixed(6); return /^-0\.0+$/.test(s) ? s.slice(1) : s; };
  const deg = (v: number) => Math.round((v / d2r) * 100) / 100;
  return [m[0][3], m[1][3], m[2][3], deg(rx), deg(ry), deg(rzz)].map(f).join(',');
}

export function sameTf(a: Mat4 | null, b: Mat4 | null): boolean {
  if (!a || !b) return false;
  for (let i = 0; i < 3; i++) if (Math.abs(a[i][3] - b[i][3]) > 5e-4) return false;
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) if (Math.abs(a[i][j] - b[i][j]) > 1e-3) return false;
  return true;
}

export const isZeroTf = (s: string | undefined) => !!s && s.split(',').every((x) => Number(x) === 0);

export function guessLivoxModel(s: string | undefined): LivoxModel {
  const m = parseHalTf(s);
  if (!m) return 'mid360';
  return Math.abs(m[1][0]) > 0.7 ? 'mid360s' : 'mid360';
}

export function housingOf(tf: Mat4, model: LivoxModel, front: boolean): Mat4 {
  return model === 'mid360s' ? mul(tf, rz(front ? 90 : -90)) : tf;
}

export function movedImu(oldTf: string | undefined, oldImu: string | undefined, newTf: Mat4, model: LivoxModel, front: boolean): string | null {
  const o = parseHalTf(oldTf), imu = parseHalTf(oldImu);
  if (!o || !imu || isZeroTf(oldTf) || isZeroTf(oldImu)) return null;
  const hOld = housingOf(o, guessLivoxModel(oldTf), front);
  const hNew = housingOf(newTf, model, front);
  return toHalTf(mul(mul(hNew, invRigid(hOld)), imu));
}

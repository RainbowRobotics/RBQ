import type { CourseEvent, Level, Pose } from '@/lib/simCourse';

type Point = { x: number; y: number };
export type AutoState = { prev: Point; hold: (Point & { face?: number }) | null; pivot: boolean };
export type AutoCmd = { st: AutoState; vx: number; vy: number; wz: number };

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v: number, a: number, b: number) => Math.max(a, Math.min(b, v));
const RAD = Math.PI / 180;
const glide = (fx: number, fy: number, maxX: number, maxY: number, gain = 100) => {
  const k = Math.min(gain, maxX / Math.abs(fx || 1e-9), maxY / Math.abs(fy || 1e-9));
  return { vx: fx * k, vy: fy * k };
};

export const autoStart = (level: Level): AutoState => ({ prev: { x: level.spawn.x, y: level.spawn.y }, hold: null, pivot: false });

export function autoStep(level: Level, state: AutoState, passed: number, ev: CourseEvent | null, pose: Pose): AutoCmd {
  const { x, y, yaw } = pose;
  let st = state;
  if (ev?.t === 'fall') {
    const g = passed > 0 ? level.gates[passed - 1] : level.spawn;
    return { st: { prev: { x: g.x, y: g.y }, hold: null, pivot: false }, vx: 0, vy: 0, wz: 0 };
  }
  if (ev?.t === 'gate') {
    const g = level.gates[ev.n - 1], next = level.gates[ev.n] ?? level.goal;
    const sideLeg = g.facing != null && 'facing' in next && next.facing === g.facing;
    const bend = wrap(Math.atan2(next.y - g.y, next.x - g.x) - (sideLeg ? Math.atan2(g.y - st.prev.y, g.x - st.prev.x) : yaw));
    st = { ...st, prev: { x: g.x, y: g.y } };
    const before = level.gates[ev.n - 2];
    const sideEnd = !sideLeg && g.facing != null && before?.facing === g.facing;
    if ((sideEnd || Math.abs(bend) > 50 * RAD) && Math.hypot(next.x - g.x, next.y - g.y) > 0.05) {
      st = { ...st, hold: { x: g.x, y: g.y, ...(sideEnd ? { face: g.facing } : {}) } };
    }
  }

  const tp = passed < level.gates.length ? level.gates[passed] : level.goal;
  if (st.hold) {
    const hx = st.hold.x - x, hy = st.hold.y - y;
    const face = st.hold.face ?? ('facing' in tp ? tp.facing : undefined);
    const keep = face != null && Math.abs(wrap(face * RAD - yaw)) <= 50 * RAD;
    if (Math.hypot(hx, hy) >= (keep ? 0.12 : 0.25)) {
      const fx = Math.cos(yaw) * hx + Math.sin(yaw) * hy, fy = -Math.sin(yaw) * hx + Math.cos(yaw) * hy;
      if (keep) return { st, ...glide(fx, fy, 0.5, 0.5), wz: clamp(2.0 * wrap(face * RAD - yaw), -1, 1) };
      const he = wrap(Math.atan2(hy, hx) - yaw);
      if (Math.abs(he) > 135 * RAD) return { st, ...glide(fx, fy, 0.5, 0.5), wz: 0 };
      return { st, vx: clamp(Math.cos(he), 0, 1) * 0.5, vy: 0, wz: clamp(2.2 * he, -1, 1) };
    }
    st = { ...st, hold: null, pivot: !keep || st.hold.face != null };
  }
  if (st.pivot) {
    const he = wrap(Math.atan2(tp.y - st.prev.y, tp.x - st.prev.x) - yaw);
    if (Math.abs(he) < 0.12) st = { ...st, pivot: false };
    return { st, vx: 0, vy: 0, wz: clamp(2.0 * he, -0.8, 0.8) };
  }

  const dx = tp.x - x, dy = tp.y - y, d = Math.hypot(dx, dy);
  const fx = Math.cos(yaw) * dx + Math.sin(yaw) * dy, fy = -Math.sin(yaw) * dx + Math.cos(yaw) * dy;
  if ('facing' in tp && tp.facing != null) {
    const turn = wrap(tp.facing * RAD - yaw);
    if (Math.abs(turn) > 50 * RAD) {
      if (d <= 0.35) return { st, vx: 0, vy: 0, wz: clamp(2.0 * turn, -0.8, 0.8) };
      const he = wrap(Math.atan2(dy, dx) - yaw);
      if (Math.abs(he) > 135 * RAD) return { st, ...glide(fx, fy, 0.5, 0.5), wz: 0 };
      return { st, vx: clamp(Math.cos(he), 0, 1) * 0.5, vy: 0, wz: clamp(2.2 * he, -1, 1) };
    }
    return { st, ...glide(fx, fy, 0.6, 1, 1.2), wz: clamp(2.0 * turn, -1, 1) };
  }
  const sx = tp.x - st.prev.x, sy = tp.y - st.prev.y, sl = Math.hypot(sx, sy) || 1;
  const cross = ((x - st.prev.x) * sy - (y - st.prev.y) * sx) / sl;
  const lineYaw = Math.atan2(sy, sx);
  const he = wrap((d > 0.8 ? lineYaw : Math.atan2(dy, dx)) - yaw);
  return {
    st,
    vx: clamp(Math.cos(he), 0, 1) * (d > 0.6 ? 1 : clamp(d, 0.35, 1)),
    vy: clamp(1.5 * cross * Math.cos(yaw - lineYaw), -0.6, 0.6) * (Math.abs(he) < 0.6 ? 1 : 0),
    wz: clamp(2.2 * he, -1, 1),
  };
}

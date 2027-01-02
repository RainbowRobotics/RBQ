import { GATE_R, groundAt, type Level } from '@/lib/simCourse';

const ROBOT_W = 0.4;
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
const tight = (w: number) => 1 / Math.min(1.4, Math.max(0.2, w - ROBOT_W));

function width(level: Level, x: number, y: number, dir: number) {
  const g0 = groundAt(level, x, y);
  if (g0 == null) return 0;
  let w = 0;
  for (const side of [1, -1]) {
    let t = 0;
    while (t < 1.2) {
      const g = groundAt(level, x - Math.sin(dir) * side * (t + 0.01), y + Math.cos(dir) * side * (t + 0.01));
      if (g == null || Math.abs(g - g0) > 0.25) break;
      t += 0.01;
    }
    w += t;
  }
  return w;
}

function segments(level: Level) {
  const p = [level.spawn, ...level.gates, level.goal];
  return p.slice(1)
    .map((b, i) => ({ a: p[i], b, len: Math.hypot(b.x - p[i].x, b.y - p[i].y), dir: Math.atan2(b.y - p[i].y, b.x - p[i].x) }))
    .filter((s) => s.len > 0.05);
}

export function steerLoad(level: Level) {
  const segs = segments(level).map((s) => ({ ...s, w: width(level, (s.a.x + s.b.x) / 2, (s.a.y + s.b.y) / 2, s.dir) }));
  let load = 0;
  segs.forEach((s, i) => {
    load += s.len * Math.max(0, tight(s.w) - 1) * 0.3;
    if (i) load += (Math.abs(wrap(s.dir - segs[i - 1].dir)) / (Math.PI / 2)) * tight(Math.min(s.w, segs[i - 1].w));
  });
  for (const g of level.gates) load += (g.facing != null ? 1.5 : 0) + Math.max(0, GATE_R - (g.r ?? GATE_R));
  return load;
}

export function longestStraight(level: Level) {
  let best = 0, run = 0, prev: { dir: number; facing?: number } | null = null;
  for (const s of segments(level)) {
    const a = s.a as { facing?: number }, b = s.b as { facing?: number };
    const facing = a.facing != null && a.facing === b.facing ? a.facing : undefined;
    run = prev && Math.abs(wrap(s.dir - prev.dir)) < (20 * Math.PI) / 180 && facing === prev.facing ? run + s.len : s.len;
    prev = { dir: s.dir, facing };
    best = Math.max(best, run);
  }
  return best;
}

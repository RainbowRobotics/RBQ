#!/usr/bin/env node
import { readFile, writeFile } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { CHAPTERS } from './sim-level-design.mjs';

const FILE = join(dirname(dirname(fileURLToPath(import.meta.url))), 'src', 'lib', 'sim', 'levels-gen.json');

const THICK = 0.15;
const ARC_STEP = 15;
const CONE_R = 0.4;
const CONE_W = 1.25;
const TURN_W = 1.0;
const r2 = (v) => +v.toFixed(3) + 0;
const RAD = Math.PI / 180;
const deg360 = (d) => ((Math.round(d) % 360) + 360) % 360;
const dist = (p, q) => Math.hypot(q[0] - p[0], q[1] - p[1]);
const dirOf = (run) => Math.atan2(run.b[1] - run.a[1], run.b[0] - run.a[0]) / RAD;

function rngOf(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = Math.imul(s ^ (s >>> 15), s | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const box = (x, y, top, hx, hy, m, yaw = 0, hz = THICK) => ({ x: r2(x), y: r2(y), z: r2(top - hz), hx: r2(hx), hy: r2(hy), hz: r2(hz), m, ...(yaw % 360 ? { yaw: r2(((yaw % 360) + 360) % 360) } : {}) });

function walk(spec, gateR) {
  let x = 0, y = 0, h = 0, w = 1.8, op = 0;
  const runs = [], cones = [], gates = [];
  const go = (nx, ny, kind) => { runs.push({ a: [x, y], b: [nx, ny], w, kind, op, face: kind === 'back' ? h + 180 : h }); x = nx; y = ny; };
  const fwd = (d, kind = 'fwd') => go(x + d * Math.cos(h * RAD), y + d * Math.sin(h * RAD), kind);
  const gate = (gx, gy, more = {}) => gates.push({ x: gx, y: gy, z: 0, ...(gateR < 0.9 ? { r: gateR } : {}), ...more });
  for (const word of spec.split(' ')) {
    const c = word[0], arg = word.slice(1);
    if (c === 'w') { w = +arg; continue; }
    op++;
    if (c === 'f') fwd(+arg);
    else if (c === '^') fwd(+arg, 'stair');
    else if (c === 'l' || c === 'r') { h += c === 'l' ? +arg : -arg; gate(x, y, { yaw: deg360(h) }); }
    else if (c === 'L' || c === 'R') {
      const [R, deg] = arg.split(',').map(Number), turn = c === 'L' ? 1 : -1;
      for (let i = 0; i < deg / ARC_STEP; i++) {
        h += (turn * ARC_STEP) / 2;
        fwd(2 * R * Math.sin((ARC_STEP / 2) * RAD), 'arc');
        h += (turn * ARC_STEP) / 2;
        if (i % 2) gate(x, y, { yaw: deg360(h) });
      }
    } else if (c === 's') {
      const narrow = w;
      w = Math.max(w, CONE_W);
      for (let i = 0; i < +arg; i++) {
        const side = i % 2 ? -1 : 1, nx = -Math.sin(h * RAD), ny = Math.cos(h * RAD);
        fwd(0.8);
        cones.push([x - nx * 0.15 * side, y - ny * 0.15 * side]);
        gate(x + nx * 0.35 * side, y + ny * 0.35 * side, { r: Math.min(gateR, CONE_R), yaw: deg360(h) });
        fwd(i === +arg - 1 ? 1.2 : 0.8);
      }
      w = narrow;
    } else if (c === '<' || c === '>') {
      const a = (h + (c === '<' ? 90 : -90)) * RAD, face = { facing: deg360(h), tol: 35 };
      gate(x, y, face);
      go(x + +arg * Math.cos(a), y + +arg * Math.sin(a), 'side');
      gate(x, y, { ...face, legEnd: true });
    } else if (c === 'b') {
      const face = { facing: deg360(h + 180), tol: 35 };
      gate(x, y, face);
      fwd(+arg, 'back');
      gate(x, y, { ...face, legEnd: true });
    } else throw new Error(`모르는 길 말: ${word}`);
  }
  return { runs, cones, gates, end: [x, y] };
}

function mergeGates(gates) {
  const out = [];
  for (const g of gates) {
    const last = out.at(-1);
    if (last && Math.hypot(g.x - last.x, g.y - last.y) < 0.05) {
      if (g.facing == null) {
        if (last.facing == null) last.yaw = g.yaw;
        continue;
      }
      if (last.facing == null) out.pop();
    }
    out.push(g);
  }
  return out.map((g) => ({ ...g, x: r2(g.x), y: r2(g.y) }));
}

function freeLinks(gates, gateR) {
  return gates.flatMap(({ legEnd, ...g }, i) => {
    const a = gates[i - 1];
    if (!a || legEnd || g.facing == null || a.facing !== g.facing) return [g];
    const yaw = deg360(Math.atan2(g.y - a.y, g.x - a.x) / RAD);
    return [{ x: r2((a.x + g.x) / 2), y: r2((a.y + g.y) / 2), z: 0, ...(gateR < 0.9 ? { r: gateR } : {}), yaw }, g];
  });
}

function straighten(runs) {
  const out = [];
  for (const run of runs) {
    const last = out.at(-1);
    const joins = last && last.op === run.op && run.kind !== 'arc' && Math.abs(dirOf(last) - dirOf(run)) < 0.5;
    if (joins) last.b = run.b;
    else out.push({ ...run });
  }
  return out;
}

function assertNoShortcut(runs, id) {
  const ptSeg = (p, a, b) => {
    const ax = b[0] - a[0], ay = b[1] - a[1];
    const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / (ax * ax + ay * ay || 1)));
    return Math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay);
  };
  let s = 0;
  const along = runs.map((r) => { const from = s; s += dist(r.a, r.b); return { ...r, from, to: s }; });
  along.forEach((p, i) => {
    for (const q of along.slice(i + 1)) {
      if (q.from - p.to <= 2.2 * Math.max(p.w, q.w)) continue;
      const near = Math.min(ptSeg(p.a, q.a, q.b), ptSeg(p.b, q.a, q.b), ptSeg(q.a, p.a, p.b), ptSeg(q.b, p.a, p.b));
      if (near < (p.w + q.w) / 2 + 0.1) throw new Error(`${id}: 길이 겹친다 (${p.b.map((v) => v.toFixed(1))})`);
    }
  });
}

const bounds = (b) => {
  const a = (b.yaw ?? 0) * RAD, c = Math.abs(Math.cos(a)), s = Math.abs(Math.sin(a));
  const ex = c * b.hx + s * b.hy, ey = s * b.hx + c * b.hy;
  return [b.x - ex, b.x + ex, b.y - ey, b.y + ey];
};
const collide = (a, b, margin) => {
  const [ax0, ax1, ay0, ay1] = bounds(a), [bx0, bx1, by0, by1] = bounds(b);
  return ax0 < bx1 + margin && bx0 < ax1 + margin && ay0 < by1 + margin && by0 < ay1 + margin;
};

const PROPS = {
  crate: (rng, x, y, z) => {
    const yaw = Math.round(rng() * 90), h = 0.3 + rng() * 0.15;
    return [box(x, y, z + h * 2, h, h, 'plank', yaw, h), box(x + 0.08, y - 0.05, z + h * 2 + 0.44, 0.22, 0.22, 'wood2', yaw + 25, 0.22)];
  },
  container: (rng, x, y, z) => {
    const yaw = rng() < 0.5 ? 0 : 90, mats = ['container', 'container2', 'container3'], i = Math.floor(rng() * 3);
    const out = [box(x, y, z + 0.8, 1.1, 0.45, mats[i], yaw, 0.4)];
    if (rng() < 0.5) out.push(box(x, y, z + 1.6, 1.1, 0.45, mats[(i + 1) % 3], yaw, 0.4));
    return out;
  },
  tree: (rng, x, y, z) => {
    const h = 0.4 + rng() * 0.3, yaw = Math.round(rng() * 90);
    return [box(x, y, z + h, 0.08, 0.08, 'wood2', 0, h / 2), box(x, y, z + h + 0.6, 0.42, 0.42, 'leaf', yaw, 0.3), box(x, y, z + h + 0.95, 0.24, 0.24, 'leaf2', yaw + 45, 0.18)];
  },
  pine: (rng, x, y, z) => {
    const yaw = Math.round(rng() * 90);
    return [box(x, y, z + 0.5, 0.45, 0.45, 'leaf2', yaw, 0.25), box(x, y, z + 0.9, 0.3, 0.3, 'leaf2', yaw + 45, 0.2), box(x, y, z + 1.25, 0.15, 0.15, 'snow', yaw, 0.175)];
  },
  rock: (rng, x, y, z) => {
    const h = 0.25 + rng() * 0.45;
    return [box(x, y, z + h * 2, 0.3 + rng() * 0.4, 0.3 + rng() * 0.3, 'rock2', Math.round(rng() * 90), h), box(x + 0.45, y + 0.2, z + 0.36, 0.22, 0.18, 'rubble', Math.round(rng() * 90), 0.18)];
  },
  post: (rng, x, y, z) => {
    const h = 0.45 + rng() * 0.3;
    return [box(x, y, z + h * 2, 0.09, 0.09, 'wood2', 0, h), box(x, y, z + h * 2 + 0.14, 0.13, 0.13, 'cone', 45, 0.07)];
  },
  scaffold: (rng, x, y, z) => {
    const h = 0.6 + rng() * 0.3, yaw = rng() < 0.5 ? 0 : 90;
    return [box(x, y, z + h * 2, 0.06, 0.06, 'scaffold', 0, h), box(x + (yaw ? 0 : 0.7), y + (yaw ? 0.7 : 0), z + h * 2, 0.06, 0.06, 'scaffold', 0, h), box(x + (yaw ? 0 : 0.35), y + (yaw ? 0.35 : 0), z + h * 2 + 0.08, 0.45, 0.05, 'beam', yaw, 0.04)];
  },
};

const MAX_BOXES = 80;

function scenery(rng, ch, course) {
  const floor = -1.6;
  const all = course.map(bounds);
  const x0 = Math.min(...all.map((b) => b[0])), x1 = Math.max(...all.map((b) => b[1]));
  const y0 = Math.min(...all.map((b) => b[2])), y1 = Math.max(...all.map((b) => b[3]));
  const out = [box((x0 + x1) / 2, (y0 + y1) / 2, floor, (x1 - x0) / 2 + 5, (y1 - y0) / 2 + 5, ch.ground, 0, 0.05)];
  const flats = course.filter((b) => b.hz === THICK && b.hx >= 0.4 && b.hy >= 0.25);
  const stride = Math.max(1, Math.ceil(flats.length / 10));
  for (let i = 0; i < flats.length && course.length + out.length < MAX_BOXES; i += stride) {
    const b = flats[i], probe = box(b.x, b.y, 0, 0.12, 0.12, 'pillar');
    const top = Math.min(...course.filter((o) => collide(o, probe, 0)).map((o) => o.z - o.hz)) - 0.002;
    out.push(box(b.x, b.y, top, 0.12, 0.12, 'pillar', 0, (top - floor) / 2));
  }
  let props = 0;
  for (let t = 0; t < 80 && props < 9; t++) {
    const b = course[Math.floor(rng() * course.length)];
    const reach = 1.7 + rng() * 2.2, dir = rng() * Math.PI * 2;
    const cluster = PROPS[ch.prop](rng, b.x + Math.cos(dir) * reach, b.y + Math.sin(dir) * reach, floor);
    if (course.length + out.length + cluster.length > MAX_BOXES) continue;
    if (cluster.some((p) => course.some((o) => collide(o, p, 0.5)) || out.slice(1).some((o) => collide(o, p, 0.1)))) continue;
    out.push(...cluster);
    props++;
  }
  return out.map((b) => ({ ...b, deco: 1 }));
}

function build(ch, index, no, id, spec) {
  const { runs, cones, gates, end } = walk(spec, ch.r);
  const lines = straighten(runs);
  assertNoShortcut(lines, id);
  const ops = [...new Set(lines.map((r) => r.op))];
  const look = (op) => { const k = (index + ops.indexOf(op)) % 3; return { m: ch.deck[k], top: r2(-0.002 * k) }; };
  const course = lines.flatMap((run) => {
    const len = dist(run.a, run.b), yaw = dirOf(run), { m, top } = look(run.op);
    const cap = run.kind === 'arc' ? (run.w / 2) * Math.tan((ARC_STEP / 2) * RAD) + 0.02 : run.w / 2 + 0.01;
    const slab = box((run.a[0] + run.b[0]) / 2, (run.a[1] + run.b[1]) / 2, top, len / 2 + cap, run.w / 2, m, yaw);
    if (run.kind !== 'stair') return [slab];
    const step = (from, rise, mat) => {
      const t = (from + 0.2) / len;
      return box(run.a[0] + (run.b[0] - run.a[0]) * t, run.a[1] + (run.b[1] - run.a[1]) * t, rise, 0.2, run.w / 2, mat, yaw);
    };
    return [slab, step(0.1, 0.08, 'stair'), step(0.5, 0.16, 'stair2'), step(0.9, 0.08, 'stair')];
  });
  const turns = lines.slice(1).flatMap((run, i) => {
    const prev = lines[i], d = Math.abs(((((run.face - prev.face) % 360) + 540) % 360) - 180);
    if (d < 45 || Math.min(prev.w, run.w) >= TURN_W) return [];
    const { m, top } = look(prev.op), half = Math.max(TURN_W, prev.w, run.w) / 2;
    return [box(run.a[0], run.a[1], top, half, half, m, dirOf(prev))];
  });
  const first = lines[0], last = lines.at(-1);
  const start = look(first.op), ahead = dirOf(first) * RAD;
  const startPad = box(-0.1 * Math.cos(ahead), -0.1 * Math.sin(ahead), start.top, 0.7, Math.max(first.w, 1.2) / 2, start.m, dirOf(first));
  const pad = Math.max(last.w, 1.2);
  const goalPad = box(end[0], end[1], 0.004, pad / 2, pad / 2, 'goalpad', dirOf(last));
  const boxes = [startPad, ...course, ...turns, ...cones.map(([x, y]) => box(x, y, 0.55, 0.1, 0.1, 'cone', 0, 0.275)), goalPad];
  return {
    spawn: { x: 0, y: 0, z: 0, yaw: first.kind === 'back' ? 180 : 0 },
    goal: { x: r2(end[0]), y: r2(end[1]), z: 0, hx: 0.5, hy: 0.5 },
    gates: freeLinks(mergeGates(gates), ch.r),
    boxes: [...boxes, ...scenery(rngOf(no * 1000), ch, boxes)],
  };
}

function generate() {
  return CHAPTERS.flatMap((ch, c) => ch.levels.map(([name, spec], index) => {
  const id = `c${String(c + 1).padStart(2, '0')}-${String(index + 1).padStart(2, '0')}`, no = c * 10 + index + 1;
    return { id, no, chapter: c + 1, name, ...(index === 0 ? { teach: ch.teach } : {}), ...build(ch, index, no, id, spec) };
  }));
}

const list = (a) => `[\n${a.map((v) => `   ${JSON.stringify(v)}`).join(',\n')}\n  ]`;
const level = ({ gates, boxes, ...head }) => `  ${JSON.stringify(head).slice(0, -1)},\n  "gates": ${list(gates)},\n  "boxes": ${list(boxes)}}`;
const out = `{"chapters": ${JSON.stringify(CHAPTERS.map((c) => c.name))},\n"levels": [\n${generate().map(level).join(',\n')}\n]}\n`;
if (process.argv.includes('--check')) {
  const now = await readFile(FILE, 'utf8').catch(() => '');
  if (out !== now) { console.error('levels-gen.json 이 생성 결과와 다릅니다 — node tools/sim-level-gen.mjs'); process.exit(1); }
} else {
  await writeFile(FILE, out);
  console.log(`[sim-level-gen] ${JSON.parse(out).levels.length}판`);
}

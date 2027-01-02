import { execFileSync } from 'node:child_process';
import path from 'node:path';
import { describe, expect, it } from 'vitest';
import { EN } from '@/lib/i18n.en';
import { CHAPTER_NAMES, GATE_R, LEVELS, groundAt, levelHash, respawnPoint, type LevelBox } from '@/lib/simCourse';
import VERIFY_JSON from './levels-verify.json';
import { longestStraight, steerLoad } from './load';
import { CHAPTERS } from '../../../tools/sim-level-design.mjs';
import { buildLevelMjcf } from '../../../tools/sim-level-mjcf.mjs';

const RAD = Math.PI / 180;
const covers = (b: LevelBox, x: number, y: number) => {
  const a = (b.yaw ?? 0) * RAD, dx = x - b.x, dy = y - b.y;
  return Math.abs(Math.cos(a) * dx + Math.sin(a) * dy) <= b.hx && Math.abs(-Math.sin(a) * dx + Math.cos(a) * dy) <= b.hy;
};

type Shape = { p: number[]; s: number[]; m: string; e?: number; yaw?: number; roll?: number };
type V = number[];
const dot = (a: V, b: V) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const add = (a: V, b: V, k = 1) => [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
function facesOf({ p, s, e = 0, yaw = 0, roll = 0 }: Shape) {
  const rot = (v: V) => {
    let [x, y, z] = v;
    [y, z] = [y * Math.cos(roll * RAD) - z * Math.sin(roll * RAD), y * Math.sin(roll * RAD) + z * Math.cos(roll * RAD)];
    [x, z] = [x * Math.cos(e * RAD) + z * Math.sin(e * RAD), -x * Math.sin(e * RAD) + z * Math.cos(e * RAD)];
    [x, y] = [x * Math.cos(yaw * RAD) - y * Math.sin(yaw * RAD), x * Math.sin(yaw * RAD) + y * Math.cos(yaw * RAD)];
    return [x, y, z];
  };
  const axes = [rot([1, 0, 0]), rot([0, 1, 0]), rot([0, 0, 1])];
  return axes.flatMap((ax, k) => [1, -1].map((side) => {
    const a = (k + 1) % 3, b = (k + 2) % 3;
    return { axis: k, n: ax.map((q) => q * side), c: add(p, ax, side * s[k]), u: axes[a], v: axes[b], hu: s[a], hv: s[b] };
  }));
}
function clippedArea(poly: V[], hu: number, hv: number) {
  for (const [i, lim] of [[0, hu], [1, hv]]) for (const sign of [1, -1]) {
    poly = poly.flatMap((a, j) => {
      const b = poly[(j + 1) % poly.length], ina = a[i] * sign <= lim, inb = b[i] * sign <= lim;
      const t = (sign * lim - a[i]) / (b[i] - a[i]);
      const cut = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
      return ina ? (inb ? [a] : [a, cut]) : inb ? [cut] : [];
    });
  }
  return Math.abs(poly.reduce((n, a, j) => { const b = poly[(j + 1) % poly.length]; return n + a[0] * b[1] - b[0] * a[1]; }, 0)) / 2;
}
function fighting(shapes: Shape[]) {
  const boxes = shapes.map((sh) => ({ sh, faces: facesOf(sh), reach: Math.hypot(sh.s[0], sh.s[1], sh.s[2]) }));
  return boxes.flatMap((A, i) => boxes.slice(i + 1).flatMap((B) => {
    if (A.sh.m === B.sh.m || Math.hypot(...add(A.sh.p, B.sh.p, -1)) > A.reach + B.reach) return [];
    return A.faces.flatMap((fa) => B.faces.filter((fb) => {
      if (dot(fa.n, fb.n) < 0.99999 || Math.abs(dot(fa.n, add(fb.c, fa.c, -1))) > 0.0005) return false;
      const corners = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([su, sv]) => {
        const d = add(add(add(fb.c, fb.u, su * fb.hu), fb.v, sv * fb.hv), fa.c, -1);
        return [dot(d, fa.u), dot(d, fa.v)];
      });
      return clippedArea(corners, fa.hu, fa.hv) > 1e-4;
    }).map(() => `${A.sh.m}/${B.sh.m}:${['x', 'y', 'z'][fa.axis]}`));
  }));
}

describe('시뮬 레벨 100판', () => {
  it('100판 — 번호 1~100 순서, 장마다 10판', () => {
    expect(LEVELS).toHaveLength(100);
    expect(new Set(LEVELS.map((l) => l.id)).size).toBe(100);
    LEVELS.forEach((l, i) => {
      expect([l.no, l.chapter]).toEqual([i + 1, Math.floor(i / 10) + 1]);
      expect(l.id).toBe(`c${String(l.chapter).padStart(2, '0')}-${String((i % 10) + 1).padStart(2, '0')}`);
    });
  });

  it('장의 첫 판은 새 요소를 알려 주는 한 줄이 있다', () => {
    for (const l of LEVELS.filter((l) => l.no % 10 === 1)) expect(l.teach, l.id).toBeTruthy();
  });

  it('장마다 이름이 있고 영어도 있다 — 레벨 지도의 탭', () => {
    expect(CHAPTER_NAMES).toEqual(CHAPTERS.map((c) => c.name));
    expect(CHAPTER_NAMES).toHaveLength(10);
    expect(CHAPTER_NAMES.filter((n) => !(n in EN))).toEqual([]);
  });

  it('판 이름과 안내는 영어가 있다', () => {
    const missing = LEVELS.flatMap((l) => [l.name, l.teach]).filter((k) => k && !(k in EN));
    expect([...new Set(missing)]).toEqual([]);
  });

  it('상자는 판당 80개 이하, 회전은 한 축만, 게이트가 있다', () => {
    for (const l of LEVELS) {
      expect(l.gates.length, l.id).toBeGreaterThan(0);
      expect(l.boxes.length, l.id).toBeLessThanOrEqual(80);
      for (const b of l.boxes) expect([b.pitch, b.roll, b.yaw].filter(Boolean).length, l.id).toBeLessThanOrEqual(1);
    }
  });

  it('판마다 발판 색이 둘 이상이고 바닥 장식이 있다', () => {
    for (const l of LEVELS) {
      const deck = new Set(l.boxes.filter((b) => !b.deco && b.m !== 'cone' && b.m !== 'goalpad').map((b) => b.m));
      expect(deck.size, l.id).toBeGreaterThanOrEqual(2);
      expect(l.boxes.some((b) => b.deco), l.id).toBe(true);
    }
  });

  it('장식은 발판을 뚫고 올라오지 않는다 — 겹치는 자리에선 발판 밑까지만', () => {
    const span = (b: LevelBox) => {
      const a = (b.yaw ?? 0) * RAD, c = Math.abs(Math.cos(a)), s = Math.abs(Math.sin(a));
      return { x: c * b.hx + s * b.hy, y: s * b.hx + c * b.hy };
    };
    const bad: string[] = [];
    for (const l of LEVELS) {
      for (const d of l.boxes.filter((b) => b.deco)) {
        for (const c of l.boxes.filter((b) => !b.deco)) {
          const ds = span(d), cs = span(c);
          if (Math.abs(d.x - c.x) >= ds.x + cs.x || Math.abs(d.y - c.y) >= ds.y + cs.y) continue;
          if (d.z + d.hz > c.z - c.hz + 0.002) bad.push(`${l.id} (${d.x}, ${d.y}) ${d.m}`);
        }
      }
    }
    expect(bad).toEqual([]);
  });

  it('장식은 물리(MJCF)에 안 들어가고 화면 도형에는 들어간다', () => {
    const box = { x: 0, y: 0, z: -0.15, hx: 1, hy: 1, hz: 0.15, m: 'c' };
    const { xml, shapes } = buildLevelMjcf({ id: 't', boxes: [box, { ...box, x: 5, deco: 1 }] }, { c: '#808080' } as never);
    expect(xml.match(/type="box"/g)).toHaveLength(1);
    expect(shapes).toHaveLength(2);
  });

  it('시작점·게이트·결승 아래에 발판이 있다', () => {
    for (const l of LEVELS) {
      for (const [p, what] of [[l.spawn, '시작'], ...l.gates.map((g, i) => [g, `게이트 ${i + 1}`] as const), [l.goal, '결승']] as const) {
        const g = groundAt(l, p.x, p.y);
        expect(g, `${l.id} ${what}`).not.toBeNull();
        expect(Math.abs((g as number) - p.z), `${l.id} ${what} 높이`).toBeLessThan(0.3);
      }
    }
  });

  it('어느 게이트에서 다시 서도 발 네 곳이 발판 위다', () => {
    const bad: string[] = [];
    for (const l of LEVELS) {
      for (let passed = 0; passed <= l.gates.length; passed++) {
        const r = respawnPoint(l, passed), c = Math.cos(r.yaw * RAD), s = Math.sin(r.yaw * RAD);
        const hang = [-0.35, 0.35].some((f) => [-0.2, 0.2].some((side) => {
          const g = groundAt(l, r.x + c * f - s * side, r.y + s * f + c * side);
          return g == null || g < r.z - 0.2;
        }));
        if (hang) bad.push(`${l.id}@${passed}`);
      }
    }
    expect(bad).toEqual([]);
  });

  it('방향을 지켜야 하는 구간은 설계의 옆·뒤 말뿐이다 — 사이를 잇는 앞 구간에선 돌아서 걸어도 된다', () => {
    const specs = CHAPTERS.flatMap((c) => c.levels.map(([, spec]) => spec));
    const bad = LEVELS.flatMap((l, i) => {
      const held = l.gates.filter((g, k) => k > 0 && g.facing != null && l.gates[k - 1].facing === g.facing).length;
      const words = specs[i].split(' ').filter((w) => '<>b'.includes(w[0])).length;
      return held === words ? [] : [`${l.no} ${held}/${words}`];
    });
    expect(bad).toEqual([]);
  });

  it('옆걸음 게이트에는 허용 각도가 있다', () => {
    for (const l of LEVELS) for (const g of l.gates) if (g.facing != null) expect(g.tol, l.id).toBeGreaterThan(0);
  });

  it('발판 위 0.8m 안을 다른 상자가 덮지 않는다', () => {
    for (const l of LEVELS) {
      for (const b of l.boxes) {
        if (b.pitch || b.roll || b.deco || b.m === 'cone') continue;
        const top = b.z + b.hz;
        const hit = l.boxes.find((o) => o !== b && o.m !== 'cone' && o.z - o.hz > top + 0.001 && o.z - o.hz < top + 0.8 && covers(o, b.x, b.y));
        expect(hit, `${l.id} (${b.x}, ${b.y}, ${top})`).toBeUndefined();
      }
    }
  });

  it('모든 판에 지금 모양의 검증 결과가 있다 — 고쳤으면 node tools/sim-verify.mjs --write', () => {
    const verify = VERIFY_JSON as Record<string, { hash: string; parMs: number; lengthM: number }>;
    for (const l of LEVELS) {
      expect(verify[l.id]?.hash, l.id).toBe(levelHash(l));
      expect(verify[l.id].parMs, l.id).toBeGreaterThan(0);
    }
    expect(Object.keys(verify)).toHaveLength(LEVELS.length);
  });

  it('조종 부담이 장마다 10% 넘게 커지고, 장의 마지막 판이 첫 판보다 어렵다', () => {
    const load = LEVELS.map(steerLoad);
    const mean = (c: number) => load.slice(c * 10, c * 10 + 10).reduce((a, b) => a + b, 0) / 10;
    for (let c = 1; c < 10; c++) expect(mean(c), `${c + 1}장`).toBeGreaterThan(mean(c - 1) * 1.1);
    for (let c = 0; c < 10; c++) expect(load[c * 10 + 9], `${c + 1}장 마지막 판`).toBeGreaterThan(load[c * 10]);
  });

  it('장마다 정한 길이보다 긴 직진이 없다', () => {
    const CAP = [3.5, 3, 3, 2.5, 2.5, 2.5, 2, 2, 2, 2];
    const bad = LEVELS.filter((l) => longestStraight(l) > CAP[l.chapter - 1] + 0.1).map((l) => `${l.id} ${longestStraight(l).toFixed(1)}`);
    expect(bad).toEqual([]);
  });

  it('고깔은 비껴가야 한다 — 고깔 반대편에서는 게이트를 지날 수 없다', () => {
    const bad: string[] = [];
    for (const l of LEVELS) {
      for (const cone of l.boxes.filter((b) => b.m === 'cone' && !b.deco)) {
        const near = l.gates.map((g) => ({ r: g.r ?? GATE_R, d: Math.hypot(g.x - cone.x, g.y - cone.y) })).sort((a, b) => a.d - b.d)[0];
        if (near.d > 0.55 || near.r >= near.d + 0.3) bad.push(`${l.id} (${cone.x}, ${cone.y}) d=${near.d.toFixed(2)} r=${near.r}`);
      }
    }
    expect(bad).toEqual([]);
  });

  it('제자리에서 도는 자리는 몸이 돌 만큼 넓다 — 반지름 0.45 m 안이 발판', () => {
    const wrap = (a: number) => Math.abs(Math.atan2(Math.sin(a), Math.cos(a)));
    const RAD = Math.PI / 180;
    const bad = LEVELS.flatMap((l) => {
      const cones = l.boxes.filter((b) => b.m === 'cone' && !b.deco);
      const pts: { x: number; y: number; z: number; facing?: number }[] = [l.spawn && { x: l.spawn.x, y: l.spawn.y, z: l.spawn.z }, ...l.gates, l.goal];
      return pts.flatMap((p, i) => {
        const a = pts.slice(0, i).reverse().find((q) => Math.hypot(q.x - p.x, q.y - p.y) > 0.05);
        const b = pts.slice(i + 1).find((q) => Math.hypot(q.x - p.x, q.y - p.y) > 0.05);
        if (!a || !b || cones.some((c) => Math.hypot(c.x - p.x, c.y - p.y) < 0.8)) return [];
        const inDir = Math.atan2(p.y - a.y, p.x - a.x);
        const turns = p.facing != null ? wrap(p.facing * RAD - inDir) > 135 * RAD : wrap(Math.atan2(b.y - p.y, b.x - p.x) - inDir) > 80 * RAD;
        if (!turns) return [];
        const off = [0, 1, 2, 3, 4, 5, 6, 7].some((k) => {
          const g = groundAt(l, p.x + 0.45 * Math.cos((k * Math.PI) / 4), p.y + 0.45 * Math.sin((k * Math.PI) / 4));
          return g == null || g < p.z - 0.2;
        });
        return off ? [`${l.id} (${p.x},${p.y})`] : [];
      });
    });
    expect(bad).toEqual([]);
  });

  it('고깔 구간은 게이트를 이은 직선이 고깔에서 몸 반폭 넘게 떨어져 있다', () => {
    const bad = LEVELS.flatMap((l) => l.boxes.filter((b) => b.m === 'cone' && !b.deco).flatMap((c) => {
      const pts = [l.spawn, ...l.gates, l.goal];
      const near = pts.slice(1).some((q, i) => {
        const p = pts[i], dx = q.x - p.x, dy = q.y - p.y;
        const t = Math.max(0, Math.min(1, ((c.x - p.x) * dx + (c.y - p.y) * dy) / (dx * dx + dy * dy || 1)));
        return Math.hypot(c.x - p.x - t * dx, c.y - p.y - t * dy) < 0.42;
      });
      return near ? [`${l.id} (${c.x},${c.y})`] : [];
    }));
    expect(bad).toEqual([]);
  });

  it('길끼리 붙지 않는다 — 길을 따라 멀리 떨어진 두 곳을 걸어서 건널 수 없다', () => {
    const merged = LEVELS.flatMap((l) => {
      const way = [l.spawn, ...l.gates, l.goal];
      const pts: { x: number; y: number; s: number }[] = [];
      let s = 0;
      way.slice(1).forEach((b, i) => {
        const a = way[i], len = Math.hypot(b.x - a.x, b.y - a.y), n = Math.max(1, Math.round(len / 0.4));
        for (let k = 0; k < n; k++) pts.push({ x: a.x + ((b.x - a.x) * k) / n, y: a.y + ((b.y - a.y) * k) / n, s: s + (len * k) / n });
        s += len;
      });
      const walkable = (p: { x: number; y: number }, q: { x: number; y: number }, d: number) => {
        const n = Math.max(1, Math.ceil(d / 0.1));
        let last = groundAt(l, p.x, p.y), gap = 0;
        for (let k = 1; k <= n; k++) {
          const g = groundAt(l, p.x + ((q.x - p.x) * k) / n, p.y + ((q.y - p.y) * k) / n);
          if (g == null) { if (++gap > 3) return false; continue; }
          if (last == null || Math.abs(g - last) > 0.2) return false;
          last = g; gap = 0;
        }
        return gap === 0;
      };
      for (let i = 0; i < pts.length; i++) {
        for (let j = i + 1; j < pts.length; j++) {
          const d = Math.hypot(pts[j].x - pts[i].x, pts[j].y - pts[i].y);
          if (d < 3 && pts[j].s - pts[i].s >= 2 * d + 1.2 && walkable(pts[i], pts[j], d)) return [l.no];
        }
      }
      return [];
    });
    expect(merged.join(' ')).toBe('');
  });

  it('제자리에서 90° 넘게 꺾지 않는다 — 뾰족한 모퉁이는 발판이 별 모양으로 겹친다', () => {
    const sharp = CHAPTERS.flatMap((c) => c.levels).filter(([, spec]) => spec.split(' ').some((w) => /^[lr]/.test(w) && +w.slice(1) > 90));
    expect(sharp.map(([name]) => name).join(' ')).toBe('');
  });

  it('첫 게이트는 시작 자리 밖이다', () => {
    const inside = LEVELS.filter((l) => Math.hypot(l.gates[0].x - l.spawn.x, l.gates[0].y - l.spawn.y) <= (l.gates[0].r ?? GATE_R));
    expect(inside.map((l) => l.no).join(' ')).toBe('');
  });

  it('두 판이 같은 순서로 걷고 꺾지 않는다(좌우를 뒤집어도) — 1·2판(왼쪽·오른쪽 배우기)만 짝이다', () => {
    const seen = new Map<string, number>();
    const same: string[] = [];
    for (const l of LEVELS.slice(2)) {
      const way: { x: number; y: number; facing?: number }[] = [l.spawn, ...l.gates, l.goal].map((p) => ({ x: p.x, y: p.y, facing: 'facing' in p ? p.facing : undefined }));
      let prev: number | null = null, acc = 0, turns = '', gait = '';
      way.slice(1).forEach((b, i) => {
        const a = way[i];
        if (Math.hypot(b.x - a.x, b.y - a.y) < 0.05) return;
        const h = (Math.atan2(b.y - a.y, b.x - a.x) * 180) / Math.PI;
        if (prev != null) acc += ((((h - prev) % 360) + 540) % 360) - 180;
        prev = h;
        while (Math.abs(acc) >= 44) { turns += acc > 0 ? 'L' : 'R'; acc -= Math.sign(acc) * 45; }
        const held = a.facing != null && a.facing === b.facing ? (Math.abs((((h - a.facing) % 360) + 540) % 360 - 180) > 135 ? 'b' : 's') : '';
        if (held !== gait) turns += held || 'f';
        gait = held;
      });
      const mirror = turns.replace(/[LR]/g, (c) => (c === 'L' ? 'R' : 'L'));
      const key = turns < mirror ? turns : mirror;
      if (seen.has(key)) same.push(`${seen.get(key)}=${l.no}`); else seen.set(key, l.no);
    }
    expect(same.join(' ')).toBe('');
  });

  it('겹쳐 깜빡일 면이 없다 — 그려지는 도형에서 색이 다른 상자의 같은 쪽 면이 한 평면에 겹치지 않는다', () => {
    const bad = LEVELS.flatMap((l) => fighting(buildLevelMjcf(l, {} as never).shapes as Shape[]).map((f) => `${l.id} ${f}`));
    expect(bad.length, bad.slice(0, 20).join(', ')).toBe(0);
  });

  it('levels-gen.json 은 생성 도구를 다시 돌린 결과와 같다', () => {
    const tool = path.resolve(__dirname, '../../../tools/sim-level-gen.mjs');
    expect(() => execFileSync(process.execPath, [tool, '--check'], { stdio: 'pipe' })).not.toThrow();
  });
});

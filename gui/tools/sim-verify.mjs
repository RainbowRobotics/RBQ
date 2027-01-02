#!/usr/bin/env node
import { execFileSync } from 'node:child_process';
import { writeSync } from 'node:fs';
import { readFile, writeFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';

const SELF = fileURLToPath(import.meta.url);
const GUI = dirname(dirname(SELF));
const PUB = join(GUI, 'public');

const STEP_MS = 4, CTL_MS = 33, TIMEOUT_MS = 240_000, MAX_FAILS = 6;

async function oneRun({ bundle, id, seed }) {
  const wallStart = Date.now();
  const realSetTimeout = setTimeout;
  let vnow = 1000, next = null, pose = null, ready = false, err = null;
  performance.now = () => vnow;
  globalThis.window = globalThis;
  window.addEventListener = () => {};
  window.__SIM_MAP = id;
  window.ReactNativeWebView = {
    postMessage(s) {
      const m = JSON.parse(s);
      if (m.t === 'ready') { ready = true; globalThis.setTimeout = (f) => { next = f; return 0; }; }
      else if (m.t === 'pose') pose = m;
      else if (m.t === 'err') err = m.m;
    },
  };
  window.__mujocoFactory = (await import('@mujoco/mujoco')).default;
  globalThis.fetch = async (url) => {
    let b;
    try { b = await readFile(join(PUB, url)); } catch { return { ok: false, status: 404, json: async () => { throw new Error(url); } }; }
    return { ok: true, status: 200, json: async () => JSON.parse(b.toString('utf8')), arrayBuffer: async () => b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength) };
  };

  const app = await import(pathToFileURL(bundle).href);
  app.startWorker();
  while (!ready && !err) await new Promise((r) => realSetTimeout(r, 10));
  if (err) throw new Error(err);

  const level = app.levelById(id);
  let s = seed * 2654435761 >>> 0;
  const rng = () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  const send = (o) => window.__simCmd(JSON.stringify(o));
  const run = (ms) => {
    for (const end = vnow + ms; vnow < end;) {
      const f = next; next = null;
      if (!f) throw new Error('물리 루프가 멈췄다');
      vnow += STEP_MS; f();
    }
  };
  send({ t: 'speed', mps: 1 });
  send({ t: 'gait', g: 'RL_TROT' });
  run(1200);

  const delay = 150 * rng();
  const jitter = () => 1 + (rng() * 0.2 - 0.1);
  const t0 = vnow;
  let st = app.autoStart(level), prog = { passed: 0, done: false };
  let falls = 0, stucks = 0, flips = 0, wrongFacing = 0, queue = [];
  const events = [];
  while (vnow - t0 < TIMEOUT_MS && falls + stucks + flips <= MAX_FAILS) {
    run(CTL_MS);
    while (queue.length && queue[0][0] <= vnow) send(queue.shift()[1]);
    const [x, y, z] = pose.xyz, p = { x, y, z, yaw: pose.rpy[2] };
    const flipped = Math.abs(pose.rpy[0]) > 1 || Math.abs(pose.rpy[1]) > 1;
    const r = app.stepCourse(level, prog, p, vnow, true);
    prog = r.prog;
    if (flipped || r.ev?.t === 'fall') {
      const to = flipped ? app.respawnPoint(level, prog.passed) : r.ev.to;
      const kind = flipped ? 'flip' : r.ev.stuck ? 'stuck' : 'fall';
      if (kind === 'flip') flips++; else if (kind === 'stuck') stucks++; else falls++;
      events.push([kind, +x.toFixed(2), +y.toFixed(2), +z.toFixed(2), prog.passed]);
      send({ t: 'spawn', ...to });
      prog = { ...prog, lowSince: null };
      st = app.autoStep(level, st, prog.passed, { t: 'fall', to }, p).st;
      queue = [];
      run(1500);
      continue;
    }
    if (r.ev?.t === 'wrongFacing') wrongFacing++;
    if (prog.done) break;
    const a = app.autoStep(level, st, prog.passed, r.ev, p);
    st = a.st;
    if (process.env.SIM_TRACE && (vnow - t0) % 330 < CTL_MS) writeSync(1, `TR ${((vnow - t0) / 1000).toFixed(1)} xyz ${x.toFixed(2)} ${y.toFixed(2)} ${z.toFixed(2)} yaw ${(p.yaw * 57.3).toFixed(0)} rp ${(pose.rpy[0] * 57.3).toFixed(0)} ${(pose.rpy[1] * 57.3).toFixed(0)} cmd ${a.vx.toFixed(2)} ${a.vy.toFixed(2)} ${a.wz.toFixed(2)} g ${prog.passed}${st.hold ? ' H' : ''}${st.pivot ? ' P' : ''}\n`);
    queue.push([vnow + delay, { t: 'cmd', vx: a.vx * jitter(), vy: a.vy * jitter(), wz: a.wz * jitter() }]);
  }
  return {
    id, seed, ok: prog.done, ms: Math.round(vnow - t0), falls, stucks, flips, wrongFacing,
    gates: `${prog.passed}/${level.gates.length}`, events, wallMs: Date.now() - wallStart,
  };
}

function summarize(id, runs) {
  const done = runs.filter((r) => r.ok).map((r) => r.ms).sort((a, b) => a - b);
  return {
    id,
    runs: runs.length,
    clears: done.length,
    clean: runs.filter((r) => r.ok && r.falls + r.stucks + r.flips === 0).length,
    falls: runs.reduce((n, r) => n + r.falls + r.stucks + r.flips, 0),
    parMs: done.length ? done[Math.floor(done.length / 2)] : null,
  };
}

async function main() {
  const args = process.argv.slice(2);
  const opt = (name, def) => { const i = args.indexOf(`--${name}`); return i >= 0 ? args[i + 1] : def; };
  const runs = Number(opt('runs', 1)), jobs = Number(opt('jobs', 1));
  if (!args.includes('--no-sync')) execFileSync(process.execPath, [join(GUI, 'tools', 'sync-mujoco.mjs')], { stdio: 'ignore' });
  const read = async (f) => JSON.parse(await readFile(join(GUI, 'src', 'lib', 'sim', f), 'utf8')).levels;
  const levels = [...await read('levels-gen.json'), ...await read('levels.json')];
  const ids = opt('only')?.split(',') ?? levels.map((l) => l.id);
  const unknown = ids.filter((id) => !levels.some((l) => l.id === id));
  if (unknown.length) { console.error(`없는 판: ${unknown.join(', ')}`); process.exit(2); }

  const { build } = await import('esbuild');
  const bundle = join(tmpdir(), `rbq-sim-verify-${process.pid}.mjs`);
  await build({
    stdin: {
      contents: "export * from '@/lib/simCourse';\nexport * from '@/lib/sim/autopilot';\nexport const startWorker = () => require('@/sim-worker/worker');\n",
      resolveDir: GUI, loader: 'ts',
    },
    bundle: true, format: 'esm', platform: 'node', outfile: bundle, alias: { '@': join(GUI, 'src') }, logLevel: 'error',
  });

  const queue = ids.flatMap((id) => Array.from({ length: runs }, (_, i) => ({ bundle, id, seed: i + 1 })));
  const results = new Map(ids.map((id) => [id, []]));
  const one = (job) => new Promise((resolve) => {
    const w = new Worker(SELF, { workerData: job });
    const fail = (e) => resolve({ ...job, ok: false, ms: 0, falls: 0, stucks: 0, flips: 0, error: String(e?.message ?? e) });
    w.once('message', (r) => { resolve(r); w.terminate(); });
    w.once('error', fail);
    w.once('exit', (code) => fail(`스레드 종료 ${code}`));
  });
  await Promise.all(Array.from({ length: jobs }, async () => {
    for (let job; (job = queue.shift());) {
      const r = await one(job);
      results.get(job.id).push(r);
      console.log(`${r.ok ? 'OK ' : 'NG '} ${r.id} #${r.seed} ${(r.ms / 1000).toFixed(1)}s 낙하 ${r.falls} 끼임 ${r.stucks} 전복 ${r.flips} 게이트 ${r.gates ?? '-'} (실제 ${((r.wallMs ?? 0) / 1000).toFixed(1)}s)${r.error ? ` — ${r.error}` : ''}`);
    }
  }));
  const app = await import(pathToFileURL(bundle).href);
  await rm(bundle, { force: true });

  const summary = ids.map((id) => summarize(id, results.get(id)));
  if (args.includes('--write')) {
    const file = join(GUI, 'src', 'lib', 'sim', 'levels-verify.json');
    const kept = JSON.parse(await readFile(file, 'utf8').catch(() => '{}'));
    for (const s of summary) {
      const level = levels.find((l) => l.id === s.id);
      if (s.clears < s.runs) delete kept[s.id];
      else kept[s.id] = { hash: app.levelHash(level), parMs: s.parMs, lengthM: +app.levelLength(level).toFixed(1) };
    }
    const rows = levels.filter((l) => kept[l.id]).map((l) => ` ${JSON.stringify(l.id)}: ${JSON.stringify(kept[l.id])}`);
    await writeFile(file, `{\n${rows.join(',\n')}\n}\n`);
  }
  const bad = summary.filter((s) => s.clears < s.runs);
  console.log(`판 ${summary.length} · 전 회차 클리어 ${summary.length - bad.length} · 실패 있는 판 ${bad.map((s) => `${s.id}(${s.clears}/${s.runs})`).join(' ') || '없음'}`);
  if (opt('out')) await writeFile(opt('out'), JSON.stringify({ summary, runs: ids.flatMap((id) => results.get(id)) }, null, 1));
  process.exit(bad.length ? 1 : 0);
}

if (isMainThread) await main();
else parentPort.postMessage(await oneRun(workerData));

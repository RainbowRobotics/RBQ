import { useEffect } from 'react';
import { create } from 'zustand';
import { robotFetch, HttpError } from '@/lib/rest';
import { robotAuth } from '@/lib/auth';
import { streamerBase } from '@/lib/endpoints';
import { demoDriver } from '@/lib/demoFlag';
import { classifyPtzState, type PtzFetch, type PtzState } from '@/lib/ptzPanel';
import { useRobot } from '@/store/robot';
import { usePtzPad } from '@/store/ptzPad';

type S = { ip: string; supported: boolean | null; gone: boolean; state: PtzState | null };
export const usePtzState = create<S>(() => ({ ip: '', supported: null, gone: false, state: null }));

useRobot.subscribe((r, p) => {
  if (r.conn !== p.conn && r.conn !== 'connected') usePtzState.setState({ ip: '', supported: null, gone: false, state: null });
});

const POLL_MS = 1000;
const FETCH_MS = 3000;

async function fetchPtzState(ip: string): Promise<PtzFetch> {
  const demo = demoDriver();
  try {
    if (demo) return classifyPtzState(200, demo.rest('/api/ptz/state'));
    const res = await robotFetch(`${streamerBase(ip)}/api/ptz/state`, { headers: robotAuth() }, FETCH_MS);
    return classifyPtzState(res.status, await res.json().catch(() => null));
  } catch (e) {
    const st = e instanceof HttpError ? e.status : (e as { status?: unknown })?.status;
    return typeof st === 'number' && st > 0 ? classifyPtzState(st, null) : { kind: 'error' };
  }
}

let inflight = false;
async function refresh() {
  const { ip, conn } = useRobot.getState();
  if (!ip || conn !== 'connected' || inflight) return;
  inflight = true;
  try {
    const r = await fetchPtzState(ip);
    if (useRobot.getState().ip !== ip) return;
    const prev = usePtzState.getState();
    const supported = r.kind === 'unsupported' ? false : r.kind === 'error' ? (prev.ip === ip ? prev.supported : null) : true;
    usePtzState.setState({ ip, supported, gone: r.kind === 'gone', state: r.kind === 'ok' ? r.state : null });
  } finally { inflight = false; }
}

export function usePtzStatePoll(on: boolean): void {
  useEffect(() => {
    if (!on) return;
    void refresh();
    const id = setInterval(() => { void refresh(); }, POLL_MS);
    return () => clearInterval(id);
  }, [on]);
}

export function usePtzView(): S {
  const ip = useRobot((s) => s.ip);
  const s = usePtzState();
  return s.ip === ip ? s : { ip, supported: null, gone: false, state: null };
}

export function ptzOriginalShot(): boolean {
  const s = usePtzState.getState();
  return usePtzPad.getState().available && s.ip === useRobot.getState().ip && !s.gone && !!s.state?.image;
}

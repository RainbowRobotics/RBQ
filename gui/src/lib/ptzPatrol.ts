import type { PtzPreset, PtzState } from '@/lib/ptzPanel';

export const PATROL_DWELLS = [5, 10, 30] as const;
export const PATROL_DWELL_DEFAULT = 10;
export const PATROL_TIMEOUT_MS = 10000;
const ARRIVE_RAD = (1 * Math.PI) / 180;
const ARRIVE_ZOOM = 0.05;

export type PatrolRun = { i: number; phase: 'move' | 'dwell'; since: number };

export function patrolArrived(p: PtzPreset, st: Pick<PtzState, 'pan' | 'tilt' | 'zoom'> | null): boolean {
  if (!st || st.pan == null || st.tilt == null || st.zoom == null) return false;
  return Math.abs(st.pan - p.pan) <= ARRIVE_RAD && Math.abs(st.tilt - p.tilt) <= ARRIVE_RAD
    && Math.abs(st.zoom - p.zoom) <= p.zoom * ARRIVE_ZOOM;
}

export const patrolStart = (now: number): PatrolRun => ({ i: 0, phase: 'move', since: now });

export function patrolStep(
  run: PatrolRun, presets: PtzPreset[], st: Pick<PtzState, 'pan' | 'tilt' | 'zoom'> | null, now: number, dwellS: number,
): { run: PatrolRun; go: boolean } | null {
  const n = presets.length;
  if (n < 2) return null;
  if (run.i >= n) return { run: patrolStart(now), go: true };
  if (run.phase === 'move') {
    if (patrolArrived(presets[run.i], st) || now - run.since >= PATROL_TIMEOUT_MS) {
      return { run: { i: run.i, phase: 'dwell', since: now }, go: false };
    }
    return { run, go: false };
  }
  if (now - run.since >= dwellS * 1000) return { run: { i: (run.i + 1) % n, phase: 'move', since: now }, go: true };
  return { run, go: false };
}

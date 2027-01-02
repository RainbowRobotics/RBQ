import type { BlackboxSession } from '@/lib/blackbox';

export type LogMark = { pos: number; level: 'ERROR' | 'FATAL'; epochMs: number };

const BIN = 0.002;

export function logMarks(s: Pick<BlackboxSession, 'logs' | 'startEpochMs' | 'tickMs' | 'frameCount'>): LogMark[] {
  const span = Math.max(1, s.frameCount - 1) * s.tickMs;
  const bins = new Map<number, LogMark>();
  for (const l of s.logs) {
    if (l.level !== 'ERROR' && l.level !== 'FATAL') continue;
    const pos = (l.epochMs - s.startEpochMs) / span;
    if (!(pos >= 0 && pos <= 1)) continue;
    const k = Math.round(pos / BIN);
    const prev = bins.get(k);
    if (!prev || (prev.level === 'ERROR' && l.level === 'FATAL')) bins.set(k, { pos, level: l.level, epochMs: l.epochMs });
  }
  return [...bins.values()].sort((a, b) => a.pos - b.pos);
}

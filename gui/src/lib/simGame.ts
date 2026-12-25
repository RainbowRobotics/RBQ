export const SIM_SPEED_CAP = 1.6;

export type LevelRecord = { bestMs: number; stars: 0 | 1 | 2 | 3; falls: number; hash: string; at: string; count: number; skipped?: boolean; splits?: number[] };
export type Records = Record<string, LevelRecord>;

export function isUnlocked(levels: { id: string; no: number }[], rec: Records, id: string, all: boolean): boolean {
  const l = levels.find((x) => x.id === id);
  if (!l) return false;
  if (all || l.no === 1 || rec[id]) return true;
  const prev = levels.find((x) => x.no === l.no - 1);
  return !!prev && !!rec[prev.id];
}

export function starsFor(ms: number, parMs: number, falls: number): 1 | 2 | 3 {
  if (parMs <= 0) return 1;
  if (ms <= parMs * 1.15 && falls === 0) return 3;
  return ms <= parMs * 1.5 ? 2 : 1;
}

export function nextTarget(ms: number, parMs: number, falls: number): { stars: 3 | 2; ms: number } | null {
  if (parMs <= 0) return null;
  const three = Math.round(parMs * 1.15), two = Math.round(parMs * 1.5);
  if (falls === 0 && ms <= three) return { stars: 3, ms: three };
  return ms <= two ? { stars: 2, ms: two } : null;
}

export const levelLabel = ({ no, chapter }: { no: number; chapter: number }) => `${chapter}-${((no - 1) % 10) + 1}`;

export function openChapter(levels: { id: string; no: number; chapter: number }[], rec: Records, currentId: string): number {
  const cur = levels.find((l) => l.id === currentId);
  if (cur && !rec[cur.id]) return cur.chapter;
  const next = levels.filter((l) => !rec[l.id]).sort((a, b) => a.no - b.no)[0];
  return next?.chapter ?? Math.max(...levels.map((l) => l.chapter));
}

export function chaseYaw(current: number, target: number, dt: number) {
  const d = Math.atan2(Math.sin(target - current), Math.cos(target - current));
  return current + d * Math.min(1, dt * 4);
}

export const canSkip = ({ falls, restarts }: { falls: number; restarts: number }) => falls >= 10 || restarts >= 3;

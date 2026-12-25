import { create } from 'zustand';
import { persist, createJSONStorage } from 'zustand/middleware';
import { fileBackedStorage } from '@/lib/fileKv';
import type { LevelRecord, Records } from '@/lib/simGame';

type SimProgressStore = {
  owner: string;
  byOwner: Record<string, Records>;
  setOwner: (userId: string | null) => void;
  recordClear: (id: string, r: { ms: number; stars: 1 | 2 | 3; falls: number; hash: string; splits?: number[] }) => boolean;
  skip: (id: string) => void;
  resetAll: () => void;
};

const EMPTY: Records = {};
export const selectRecords = (s: Pick<SimProgressStore, 'owner' | 'byOwner'>): Records => s.byOwner[s.owner] ?? EMPTY;

export const useSimProgress = create<SimProgressStore>()(
  persist(
    (set, get) => {
      const put = (id: string, rec: LevelRecord) => {
        const { owner, byOwner } = get();
        set({ byOwner: { ...byOwner, [owner]: { ...byOwner[owner], [id]: rec } } });
      };
      return {
        owner: 'anon',
        byOwner: {},
        setOwner: (userId) => {
          const apply = () => set({ owner: userId ?? 'anon' });
          const p = useSimProgress.persist;
          if (p.hasHydrated()) return apply();
          const off = p.onFinishHydration(() => { off(); apply(); });
        },
        recordClear: (id, { ms, stars, falls, hash, splits }) => {
          const prev = selectRecords(get())[id];
          const same = prev && !prev.skipped && prev.hash === hash ? prev : undefined;
          const better = !same || ms < same.bestMs;
          put(id, {
            bestMs: better ? ms : same.bestMs,
            stars: Math.max(stars, same?.stars ?? 0) as LevelRecord['stars'],
            falls: better ? falls : same.falls,
            splits: better ? splits : same.splits,
            hash, at: new Date().toISOString(), count: (prev?.count ?? 0) + 1,
          });
          return better;
        },
        skip: (id) => {
          if (!selectRecords(get())[id]) put(id, { bestMs: 0, stars: 0, falls: 0, hash: '', at: new Date().toISOString(), count: 0, skipped: true });
        },
        resetAll: () => set({ byOwner: { ...get().byOwner, [get().owner]: {} } }),
      };
    },
    {
      name: 'rbq-sim-progress',
      storage: createJSONStorage(() => fileBackedStorage),
      version: 2,
      partialize: (s) => ({ byOwner: s.byOwner }),
      migrate: (old, version) => {
        if (version >= 2) return old as SimProgressStore;
        const cleared = (old as { cleared?: Record<string, { best: number; at: string; count: number }> }).cleared ?? {};
        const anon: Records = {};
        for (const [id, r] of Object.entries(cleared)) anon[id] = { bestMs: Math.round(r.best * 1000), stars: 1, falls: 0, hash: '', at: r.at, count: r.count };
        return { byOwner: { anon } } as unknown as SimProgressStore;
      },
    },
  ),
);

import { create } from 'zustand';

export type FrontFootMode = 'world' | 'gesture';

export const useFrontFootMode = create<{
  mode: FrontFootMode | null;
  setMode: (mode: FrontFootMode | null) => void;
}>((set) => ({
  mode: null,
  setMode: (mode) => set({ mode }),
}));

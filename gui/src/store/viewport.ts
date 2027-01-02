import { useCallback, useEffect, useState } from 'react';
import { create } from 'zustand';

export type ViewMode = { key: string; exit: () => void; leave: () => void; hideDocks?: boolean; pic43?: boolean; stand?: () => boolean };

export const spectateTop = (ddBelow: boolean) => (ddBelow ? 104 : 60);
export const SPECTATE_PILL = { mt: 8, h: 40 };
export function homeColumn(o: {
  ddBelow: boolean; spectating: boolean; statusH: number; bannerH: number;
  winH?: number; bottomH?: number; toolH?: number; need?: number;
}) {
  const limit = o.winH == null ? Infinity : o.winH - (o.bottomH ?? 0) - 8;
  const need = o.need ?? 0;
  const first = (spect: boolean) => (spect ? spectateTop(o.ddBelow) + SPECTATE_PILL.mt + SPECTATE_PILL.h + 8 : o.ddBelow ? 108 : 76);
  const bannerAt = (spect: boolean, status: boolean) => (status ? first(spect) + o.statusH + 6 : spect ? first(spect) : 104);
  let showSpectate = o.spectating;
  let showStatus = true;
  const short = () => need > 0 && bannerAt(showSpectate, showStatus && o.statusH > 0) + need > limit;
  if (short() && o.statusH > 0) showStatus = false;
  if (short() && showSpectate) showSpectate = false;
  const banner = bannerAt(showSpectate, showStatus && o.statusH > 0);
  const tool = banner + (o.bannerH > 0 ? o.bannerH + 8 : 0);
  return {
    status: first(showSpectate), showStatus, showSpectate, banner, tool,
    toolFits: tool + (o.toolH ?? 0) <= limit,
    toastRoom: limit - banner,
  };
}

export function videoBox(w: number, h: number, o: { fill?: boolean; pic43?: boolean } = {}) {
  if (!(w && h)) return { w: 0, h: 0 };
  if (o.fill) return { w, h };
  const bw = Math.min(w, (h * 16) / 9);
  return { w: bw, h: o.pic43 ? Math.min(h, (bw * 3) / 4) : (bw * 9) / 16 };
}

export function useHomeColumn(spectating: boolean, winH: number, toolH = 0) {
  const ddBelow = useViewport((s) => s.ddBelow);
  const statusH = useViewport((s) => s.statusH);
  const bannerH = useViewport((s) => s.bannerH);
  const need = useViewport((s) => s.toastNeed);
  const bottomH = useViewport((s) => bottomUsed(s.bottomUse));
  return homeColumn({ ddBelow, spectating, statusH, bannerH, winH, bottomH, toolH, need });
}

export type SideDock = { edge: number; up: number };
export type SideCard = { edge: number; top: number; bottom: number };

type ViewportState = {
  key: string;
  p2g: boolean;
  ptzSens: number;
  ddOpen: boolean;
  setDdOpen: (v: boolean) => void;
  barPopOpen: boolean;
  setBarPopOpen: (v: boolean) => void;
  ddBelow: boolean;
  setDdBelow: (v: boolean) => void;
  statusH: number;
  setStatusH: (h: number) => void;
  bannerH: number;
  setBannerH: (h: number) => void;
  bottomUse: Record<string, number>;
  setBottomUse: (key: string, h: number) => void;
  sideDock: Record<'left' | 'right', SideDock>;
  setSideDock: (side: 'left' | 'right', d: SideDock) => void;
  sideCard: Record<'left' | 'right', SideCard | null>;
  setSideCard: (side: 'left' | 'right', d: SideCard | null) => void;
  toastNeed: number;
  setToastNeed: (h: number) => void;
  viewMode: ViewMode | null;
  setViewMode: (v: ViewMode | null) => void;
  setKey: (k: string) => void;
  setP2g: (v: boolean) => void;
  setPtzSens: (v: number) => void;
};

export function useBottomUse(key: string, bottom: number, on = true) {
  const [h, setH] = useState(0);
  const up = on && h > 0 ? bottom + h : 0;
  useEffect(() => { useViewport.getState().setBottomUse(key, up); }, [key, up]);
  useEffect(() => () => useViewport.getState().setBottomUse(key, 0), [key]);
  return useCallback((e: { nativeEvent: { layout: { height: number } } }) => setH(e.nativeEvent.layout.height), []);
}
export function useSideDock(side: 'left' | 'right', inset: number, bottom: number) {
  const [size, setSize] = useState({ w: 0, h: 0 });
  useEffect(() => { if (size.w) useViewport.getState().setSideDock(side, { edge: inset + size.w, up: bottom + size.h }); }, [side, inset, bottom, size.w, size.h]);
  useEffect(() => () => useViewport.getState().setSideDock(side, { edge: 0, up: 0 }), [side]);
  return useCallback((e: { nativeEvent: { layout: { width: number; height: number } } }) => {
    const { width: w, height: h } = e.nativeEvent.layout;
    setSize((s) => (s.w === w && s.h === h ? s : { w, h }));
  }, []);
}
export const bottomUsed = (u: Record<string, number>) => Math.max(0, ...Object.values(u));

export const useViewport = create<ViewportState>((set) => ({
  key: 'pose3d',
  maximized: true,
  p2g: false,
  ptzSens: 0.6,
  ddOpen: false,
  setDdOpen: (ddOpen) => set({ ddOpen }),
  barPopOpen: false,
  setBarPopOpen: (barPopOpen) => set({ barPopOpen }),
  ddBelow: false,
  setDdBelow: (ddBelow) => set({ ddBelow }),
  statusH: 0,
  setStatusH: (statusH) => set({ statusH: Math.round(statusH) }),
  bannerH: 0,
  setBannerH: (bannerH) => set({ bannerH: Math.round(bannerH) }),
  bottomUse: {},
  toastNeed: 0,
  setToastNeed: (h) => set({ toastNeed: Math.round(h) }),
  setBottomUse: (key, h) => set((s) => (s.bottomUse[key] === Math.round(h) ? s : { bottomUse: { ...s.bottomUse, [key]: Math.round(h) } })),
  sideDock: { left: { edge: 0, up: 0 }, right: { edge: 0, up: 0 } },
  setSideDock: (side, d) => set((s) => ({ sideDock: { ...s.sideDock, [side]: d } })),
  sideCard: { left: null, right: null },
  setSideCard: (side, d) => set((s) => ({ sideCard: { ...s.sideCard, [side]: d } })),
  viewMode: null,
  setViewMode: (viewMode) => set({ viewMode }),
  setKey: (k) => {
    const m = useViewport.getState().viewMode;
    const leaving = m && m.key !== k ? m : null;
    set({ key: k, ...(leaving ? { viewMode: null } : {}) });
    leaving?.leave();
  },
  setP2g: (v) => set({ p2g: v }),
  setPtzSens: (ptzSens) => set({ ptzSens }),
}));

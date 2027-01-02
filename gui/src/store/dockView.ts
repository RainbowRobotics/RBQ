import { create } from 'zustand';
import { useRobot } from '@/store/robot';

export const START_WAIT_MS = 8000;

type DockViewState = {
  open: boolean;
  starting: boolean;
  paused: boolean;
  dockedAt: number | null;
  closedAt: number | null;
  show: () => void;
  start: () => void;
  hide: () => void;
  setPaused: (paused: boolean) => void;
  setDockedAt: (dockedAt: number | null) => void;
};

const accepts = () => (useRobot.getState().robot?.gait_id ?? -1) >= 1;
const status = () => useRobot.getState().robot?.docking_status ?? 0;
let from = 0;
let timer: ReturnType<typeof setTimeout> | undefined;

export const useDockView = create<DockViewState>((set) => ({
  open: false,
  starting: false,
  paused: false,
  dockedAt: null,
  closedAt: null,
  show: () => set({ open: true }),
  start: () => {
    from = status();
    clearTimeout(timer);
    timer = setTimeout(() => set({ starting: false }), START_WAIT_MS);
    set({ open: true, starting: accepts() });
  },
  hide: () => set((s) => (s.open ? { open: false, starting: false, paused: false, closedAt: Date.now() } : { paused: false })),
  setPaused: (paused) => set({ paused }),
  setDockedAt: (dockedAt) => set({ dockedAt }),
}));

useRobot.subscribe(() => {
  if (useDockView.getState().starting && (status() !== from || !accepts())) useDockView.setState({ starting: false });
});

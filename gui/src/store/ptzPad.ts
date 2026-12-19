import { create } from 'zustand';

type S = { available: boolean; on: boolean; x: number; y: number; lt: number; rt: number };
const IDLE = { x: 0, y: 0, lt: 0, rt: 0 };
export const usePtzPad = create<S>(() => ({ available: false, on: false, ...IDLE }));

export const ptzPad = {
  setAvailable(v: boolean) {
    if (v) usePtzPad.setState({ available: true });
    else usePtzPad.setState({ available: false, on: false, ...IDLE });
  },
  toggle(): boolean {
    const s = usePtzPad.getState();
    if (!s.available) return false;
    usePtzPad.setState({ on: !s.on, ...IDLE });
    return true;
  },
  take(x: number, y: number, lt: number, rt: number): boolean {
    if (!usePtzPad.getState().on) return false;
    usePtzPad.setState({ x, y, lt, rt });
    return true;
  },
  clear() { usePtzPad.setState(IDLE); },
};

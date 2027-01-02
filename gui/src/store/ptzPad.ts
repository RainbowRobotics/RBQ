import { create } from 'zustand';

type S = { available: boolean; on: boolean; hold: boolean; x: number; y: number; lt: number; rt: number };
const IDLE = { x: 0, y: 0, lt: 0, rt: 0 };
const pushed = (x: number, y: number, lt: number, rt: number) => Math.hypot(x, y) > 0.1 || lt > 0.1 || rt > 0.1;
export const usePtzPad = create<S>(() => ({ available: false, on: false, hold: false, ...IDLE }));

export const ptzPad = {
  setAvailable(v: boolean) {
    if (v) usePtzPad.setState({ available: true });
    else usePtzPad.setState((s) => ({ available: false, on: false, hold: s.hold || (s.on && pushed(s.x, s.y, s.lt, s.rt)), ...IDLE }));
  },
  toggle(): boolean {
    const s = usePtzPad.getState();
    if (!s.available) return false;
    usePtzPad.setState({ on: !s.on, hold: false, ...IDLE });
    return true;
  },
  take(x: number, y: number, lt: number, rt: number): boolean {
    const s = usePtzPad.getState();
    if (s.hold) {
      if (pushed(x, y, lt, rt)) return true;
      usePtzPad.setState({ hold: false });
    }
    if (!s.on) return false;
    usePtzPad.setState({ x, y, lt, rt });
    return true;
  },
  clear() { usePtzPad.setState(IDLE); },
};

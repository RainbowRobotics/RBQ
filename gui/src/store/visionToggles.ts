import { create } from 'zustand';
import { actions, restErrorText, VISION_PROGRAM } from '@/lib/rest';
import { setNightMode } from '@/lib/vision';
import { setStealthMode } from '@/lib/stealth';
import { bindRobotCache, useRobotSettings } from '@/store/robotSettings';
import { useRobot } from '@/store/robot';

type VisionToggles = {
  night: boolean;
  stealth: boolean;
  guide: boolean;
  faceDetect: boolean;
  faceReported: boolean;
  facePendingUntil: number;
  hmStairs: boolean;
  hmEdge: boolean;
  resIdx: number;
  dockScan: boolean;
  dockScanAvail: boolean;
  dockOverride: boolean;
  irProjector: boolean;
  irPendingUntil: number;
  err: string;
  toNight: (ip: string, v: boolean) => Promise<string>;
  toProjector: (ip: string, v: boolean) => Promise<string>;
  toStealth: (ip: string, v: boolean) => Promise<string>;
  toGuide: (ip: string, v: boolean) => void;
  toFace: (ip: string, v: boolean) => Promise<string>;
  putHeightmap: (ip: string, key: 'stairs' | 'edge', on: boolean) => Promise<string>;
  readHeightmap: (ip: string) => Promise<boolean | null>;
  toRes: (ip: string, i: number, w: number, h: number) => Promise<string>;
  toDockScan: (ip: string, v: boolean) => Promise<string>;
  setDockOverride: (v: boolean) => void;
};

export const PROJECTOR_PENDING_MS = 4000;

export const FACE_PENDING_MS = 5000;

export const HM_PENDING_MS = 1500;
let hmPutAt = 0;

const sent = (p: Promise<unknown>, undo: Partial<VisionToggles>): Promise<string> => p.then(() => '', (e: unknown) => {
  const err = restErrorText(e);
  useVisionToggles.setState({ err, ...undo });
  return err;
});

export const useVisionToggles = create<VisionToggles>((set, get) => ({
  night: false, stealth: false, guide: false, faceDetect: false, faceReported: false, facePendingUntil: 0,
  hmStairs: false, hmEdge: false, resIdx: 0, dockScan: true, dockScanAvail: true, dockOverride: false, err: '',
  irProjector: false, irPendingUntil: 0,
  toProjector: (ip, v) => {
    set({ err: '', irProjector: v, irPendingUntil: Date.now() + PROJECTOR_PENDING_MS });
    return sent(actions.irProjector(ip, v), { irProjector: !v, irPendingUntil: 0 });
  },

  toNight: (ip, v) => {
    set({ err: '', night: v });
    return sent(setNightMode(ip, v), { night: !v });
  },
  toStealth: (ip, v) => {
    set({ err: '', stealth: v });
    return sent(setStealthMode(ip, v), { stealth: !v });
  },
  toGuide: (_ip, v) => set({ err: '', guide: v }),
  toFace: (ip, v) => {
    set({ err: '', faceDetect: v, facePendingUntil: Date.now() + FACE_PENDING_MS });
    return sent(actions.visionFaceDetect(ip, v).then((r) => {
      if (r?.program === VISION_PROGRAM.FaceDetection) set({ faceReported: true });
    }), { faceDetect: !v, facePendingUntil: 0 });
  },
  putHeightmap: (ip, key, on) => {
    const prev = { s: get().hmStairs, e: get().hmEdge };
    const stairs = key === 'stairs' ? on : prev.s;
    const edge = key === 'edge' ? on : prev.e;
    const disableBoth = key === 'stairs' && !on;
    const eff = disableBoth ? false : edge;
    hmPutAt = Date.now();
    set({ err: '', hmStairs: stairs, hmEdge: eff });
    return sent(actions.visionHeightmapSettings(ip, stairs, eff, disableBoth ? undefined : key), { hmStairs: prev.s, hmEdge: prev.e });
  },
  readHeightmap: async (ip) => {
    const at = hmPutAt;
    const stale = () => useRobot.getState().ip !== ip || hmPutAt !== at || Date.now() - hmPutAt < HM_PENDING_MS;
    try {
      const s = (await actions.visionHeightmapRead(ip))?.settings;
      if (stale()) return null;
      if (typeof s?.stairs !== 'boolean' || typeof s.edge !== 'boolean') return false;
      set({ hmStairs: s.stairs, hmEdge: s.edge });
      return true;
    } catch (e: any) {
      return stale() || e?.status === 429 ? null : false;
    }
  },
  toRes: (ip, i, w, h) => {
    const prev = get().resIdx;
    set({ err: '', resIdx: i });
    return sent(actions.visionWebrtcResolution(ip, w, h), { resIdx: prev });
  },
  toDockScan: (ip, v) => {
    set(v ? { err: '', dockScan: true, dockOverride: false } : { err: '', dockScan: false });
    return sent(actions.visionDockScan(ip, v), { dockScan: !v });
  },
  setDockOverride: (v) => { if (get().dockOverride !== v) set({ dockOverride: v }); },
}));

export const dockScanOn = (s: Pick<VisionToggles, 'dockScan' | 'dockScanAvail'>) => s.dockScan && s.dockScanAvail;

bindRobotCache(useVisionToggles,
  ['night', 'stealth', 'guide', 'hmStairs', 'hmEdge', 'resIdx', 'dockScan', 'irProjector'], 'vision');
let faceSerial = '';
useRobotSettings.subscribe(({ serial }) => {
  if (!serial || serial === faceSerial) return;
  if (faceSerial) useVisionToggles.setState({ faceDetect: false, faceReported: false, facePendingUntil: 0 });
  faceSerial = serial;
});

let wasDocking = false;
useRobot.subscribe((s) => {
  const st = s.robot?.docking_status;
  const now = st != null && st >= 1 && st <= 7;
  if (now && !wasDocking) useVisionToggles.getState().setDockOverride(false);
  wasDocking = now;
});

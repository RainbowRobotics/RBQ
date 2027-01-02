
export const ZOOMS = [1, 3, 8, 16, 32] as const;

export const STICK_R = 80;
export const TAP_SLOP = 10;
export const TAP_MS = 350;
export const RULER_PX = 28;
export const BOX_HOLD_MS = 400;
export const BOX_MIN = 24;

export function fineCurve(x: number, y: number): { x: number; y: number } {
  const m = Math.min(1, Math.hypot(x, y));
  return { x: x * m, y: y * m };
}

export function dragToStick(dx: number, dy: number, r = STICK_R): { x: number; y: number } {
  const d = Math.hypot(dx, dy);
  if (!(d > 0) || !(r > 0)) return { x: 0, y: 0 };
  const k = Math.min(1, d / r) / d;
  return { x: dx * k, y: -dy * k };
}

export function knobOffset(dx: number, dy: number, r = STICK_R): { x: number; y: number } {
  const d = Math.hypot(dx, dy);
  if (d <= r || !(d > 0)) return { x: dx, y: dy };
  return { x: (dx / d) * r, y: (dy / d) * r };
}

export function isTap(moved: number, ms: number): boolean {
  return moved <= TAP_SLOP && ms <= TAP_MS;
}

export function pinchSpeed(ratio: number): number {
  if (!(ratio > 0) || !Number.isFinite(ratio)) return 0;
  const v = Math.round(Math.log2(ratio) * 4);
  return Math.max(-4, Math.min(4, v));
}

export function pinchStep(idx: number, ratio: number): number {
  const i = Math.max(0, Math.min(ZOOMS.length - 1, idx));
  if (!(ratio > 0)) return i;
  if (ratio > 1.4) return Math.min(ZOOMS.length - 1, i + 1);
  if (ratio < 1 / 1.4) return Math.max(0, i - 1);
  return i;
}

export function rulerSpeed(dx: number): number {
  if (!Number.isFinite(dx)) return 0;
  const v = Math.trunc(dx / RULER_PX);
  return Math.max(-4, Math.min(4, v));
}

export function stepAt(zoom: number | null): number {
  if (zoom == null || !Number.isFinite(zoom)) return -1;
  return ZOOMS.findIndex((z) => Math.abs(zoom - z) <= z * 0.05);
}

export function panToMapDeg(panRad: number | null): number | null {
  if (panRad == null || !Number.isFinite(panRad)) return null;
  return (-panRad * 180) / Math.PI;
}

export function boxRatio(viewW: number, viewH: number, boxW: number, boxH: number): number {
  if (!(viewW > 0 && viewH > 0 && boxW > 0 && boxH > 0)) return 1;
  return Math.min(viewW / boxW, viewH / boxH);
}

export function boxZoomStep(cur: number, ratio: number): (typeof ZOOMS)[number] | null {
  if (!(cur > 0) || !(ratio > 0) || !Number.isFinite(cur * ratio)) return null;
  const target = Math.min(32, Math.max(1, cur * ratio));
  const step = [...ZOOMS].reverse().find((z) => z <= target + 1e-9) ?? 1;
  return step > cur * 1.05 ? step : null;
}

import type { CamCalib } from '@/lib/cameraCalib';

export const ZC_MIN = 0.12;
const R2_MAX = 4;

export type CamPoint = { u: number; v: number; zc: number };

export function projectBodyPoint(cal: CamCalib, bx: number, by: number, bz: number): CamPoint | null {
  const { fx, fy, cx, cy, coeffs, tf } = cal;
  const k1 = coeffs[0], k2 = coeffs[1], p1 = coeffs[2], p2 = coeffs[3], k3 = coeffs[4], k4 = coeffs[5] ?? 0, k5 = coeffs[6] ?? 0, k6 = coeffs[7] ?? 0;
  const dx = bx - tf[3], dy = by - tf[7], dz = bz - tf[11];
  const xc = tf[0] * dx + tf[4] * dy + tf[8] * dz;
  const yc = tf[1] * dx + tf[5] * dy + tf[9] * dz;
  const zc = tf[2] * dx + tf[6] * dy + tf[10] * dz;
  if (zc <= ZC_MIN) return null;
  const xn = xc / zc, yn = yc / zc, r2 = xn * xn + yn * yn;
  if (r2 > R2_MAX) return null;
  const den = 1 + k4 * r2 + k5 * r2 * r2 + k6 * r2 * r2 * r2;
  if (den <= 0) return null;
  const radial = (1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2) / den;
  const xd = xn * radial + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn);
  const yd = yn * radial + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn;
  return { u: fx * xd + cx, v: fy * yd + cy, zc };
}

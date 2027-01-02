import type { DecodedCloud } from './dracoDecode';

export const POINTCLOUD_Z_MAGIC = 0x5a50;
const HEADER_BYTES = 2 + 2 + 4 + 64;
const Z_HEADER_BYTES = HEADER_BYTES + 1 + 1 + 4 * 3 + 4 + 4 + 4;
const Z_MAX_POINTS = 1 << 20;

export function decodePointCloudZ(data: ArrayBuffer, maxPoints = Z_MAX_POINTS): { sensorId: number; tf: Float32Array; cloud: DecodedCloud } | null {
  if (data.byteLength < Z_HEADER_BYTES) return null;
  const dv = new DataView(data);
  if (dv.getUint16(0, true) !== POINTCLOUD_Z_MAGIC || dv.getUint8(HEADER_BYTES) !== 1) return null;
  const sensorId = dv.getUint16(2, true);
  const n = dv.getUint32(4, true);
  if (n > maxPoints) return null;
  const keep = (dv.getUint8(HEADER_BYTES + 1) & 1) !== 0;
  const b0 = HEADER_BYTES + 2;
  const ox = dv.getFloat32(b0, true), oy = dv.getFloat32(b0 + 4, true), oz = dv.getFloat32(b0 + 8, true);
  const step = dv.getFloat32(b0 + 12, true), amin = dv.getFloat32(b0 + 16, true), astep = dv.getFloat32(b0 + 20, true);
  const bytes = new Uint8Array(data, Z_HEADER_BYTES);
  const L = bytes.length;
  const positions = new Float32Array(n * 3);
  const reflectivity = new Float32Array(n);
  let i8 = 0, pad = 0, acc = 0, k = 0;
  let A0 = 4, N0 = 1, A1 = 4, N1 = 1, A2 = 4, N2 = 1, A3 = 4, N3 = 1;
  let x1 = 0, y1 = 0, z1 = 0, a1 = 0, x2 = 0, y2 = 0, z2 = 0, a2 = 0;
  for (let i = 0; i < n; i++) {
    const two = keep && i >= 2;
    for (let c = 0; c < 4; c++) {
      let a, nn;
      if (c === 0) { a = A0; nn = N0; } else if (c === 1) { a = A1; nn = N1; } else if (c === 2) { a = A2; nn = N2; } else { a = A3; nn = N3; }
      let kk = Math.clz32(nn) - Math.clz32(a);
      if (kk < 0) kk = 0;
      if ((nn << kk) < a) kk++;
      if (kk > 24) kk = 24;
      let q = 0;
      for (;;) {
        while (k <= 24) { if (i8 < L) acc |= bytes[i8++] << (24 - k); else pad++; k += 8; }
        let z = Math.clz32(~acc);
        if (z > k) z = k;
        if (z > 20 - q) z = 20 - q;
        q += z; acc <<= z; k -= z;
        if (q >= 20 || k > 0) break;
      }
      let need = 32;
      if (q < 20) { acc <<= 1; k--; need = kk; }
      let r = 0;
      while (need > 0) {
        while (k <= 24) { if (i8 < L) acc |= bytes[i8++] << (24 - k); else pad++; k += 8; }
        const t = need < 16 ? need : 16;
        r = r * (1 << t) + (acc >>> (32 - t)); acc <<= t; k -= t; need -= t;
      }
      const v = q < 20 ? q * (1 << kk) + r : r;
      a += v; nn++;
      if (nn >= 64 || a >= 1073741824) { a = (a + 1) >>> 1; nn = (nn + 1) >>> 1; }
      const d = (v & 1) ? -((v + 1) >>> 1) : (v >>> 1);
      if (c === 0) { A0 = a; N0 = nn; const p = two ? x2 : x1; x2 = x1; x1 = p + d; }
      else if (c === 1) { A1 = a; N1 = nn; const p = two ? y2 : y1; y2 = y1; y1 = p + d; }
      else if (c === 2) { A2 = a; N2 = nn; const p = two ? z2 : z1; z2 = z1; z1 = p + d; }
      else { A3 = a; N3 = nn; const p = two ? a2 : a1; a2 = a1; a1 = p + d; }
    }
    if (pad > 4) return null;
    positions[3 * i] = ox + x1 * step; positions[3 * i + 1] = oy + y1 * step; positions[3 * i + 2] = oz + z1 * step;
    reflectivity[i] = amin + a1 * astep;
  }
  if (pad * 8 > k) return null;
  return { sensorId, tf: new Float32Array(data.slice(8, HEADER_BYTES)), cloud: { positions, reflectivity, count: n } };
}

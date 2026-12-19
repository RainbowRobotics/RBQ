import { create } from 'zustand';
import { zBitReader } from './elevationMap';

export const WALLMAP_MAGIC = 0x574d;
const HEADER_BYTES = 2 + 4 + 4 + 4 + 64;
export const WALLMAP_Z_MAGIC = 0x5a57;
export const WALLMAP_CODEC_HELLO = 'wz1';
const Z_HEADER_BYTES = 2 + 1 + 4 * 3 + 64;
const Z_MAX_CELLS = 320 * 320;

export type WallMapFrame = {
  rows: number;
  cols: number;
  gs: number;
  cells: Uint8Array;
  tf: Float32Array;
  at: number;
};

export function wallMapPose(tf: Float32Array): { x: number; y: number; yaw: number } | null {
  if (tf[0] === 0 && tf[5] === 0 && tf[10] === 0 && tf[15] === 0) return null;
  return { x: tf[3], y: tf[7], yaw: Math.atan2(tf[4], tf[0]) };
}

type WallMapStore = {
  frame?: WallMapFrame;
  apply: (f: WallMapFrame) => void;
  reset: () => void;
};

export const useWallMap = create<WallMapStore>((set) => ({
  frame: undefined,
  apply: (f) => set({ frame: f }),
  reset: () => set({ frame: undefined }),
}));

export function decodeWallMapZ(data: ArrayBuffer): Omit<WallMapFrame, 'at'> | null {
  if (data.byteLength < Z_HEADER_BYTES) return null;
  const dv = new DataView(data);
  if (dv.getUint16(0, true) !== WALLMAP_Z_MAGIC || dv.getUint8(2) !== 1) return null;
  const rows = dv.getInt32(3, true);
  const cols = dv.getInt32(7, true);
  const gs = dv.getFloat32(11, true);
  if (rows <= 0 || cols <= 0 || rows * cols > Z_MAX_CELLS) return null;
  const n = rows * cols;
  const tf = new Float32Array(data.slice(15, Z_HEADER_BYTES));
  const br = zBitReader(new Uint8Array(data, Z_HEADER_BYTES));
  const len = br.rice();
  const cells = new Uint8Array(n);
  let prev = 255;
  for (let i = 0; i < n; ) {
    const v = br.bit() ? (prev === 0 ? 255 : 0) : br.bits(8);
    const l = len();
    if (br.bad || l >= n - i) return null;
    cells.fill(v, i, i + l + 1);
    i += l + 1;
    prev = v;
  }
  return { rows, cols, gs, cells, tf };
}

export function handleWallMapFrame(data: ArrayBuffer) {
  if (data.byteLength <= HEADER_BYTES) return;
  const dv = new DataView(data);
  if (dv.getUint16(0, true) === WALLMAP_Z_MAGIC) {
    const z = decodeWallMapZ(data);
    if (z) useWallMap.getState().apply({ ...z, at: Date.now() });
    return;
  }
  if (dv.getUint16(0, true) !== WALLMAP_MAGIC) return;
  const rows = dv.getInt32(2, true);
  const cols = dv.getInt32(6, true);
  const gs = dv.getFloat32(10, true);
  const n = rows * cols;
  if (rows <= 0 || cols <= 0 || n <= 0) return;
  if (data.byteLength < HEADER_BYTES + n) return;
  const cells = new Uint8Array(data, HEADER_BYTES, n);
  const tf = new Float32Array(data.slice(14, HEADER_BYTES));
  useWallMap.getState().apply({ rows, cols, gs, cells, tf, at: Date.now() });
}

export function attachWallmapChannel(pc: any) {
  try {
    const dc = pc.createDataChannel('wall-map');
    dc.binaryType = 'arraybuffer';
    dc.onopen = () => {
      try { dc.send(WALLMAP_CODEC_HELLO); } catch {}
    };
    dc.onmessage = (e: any) => {
      const d = e?.data;
      if (d instanceof ArrayBuffer) handleWallMapFrame(d);
    };
  } catch {}
}

import { create } from 'zustand';
import { utf8 } from './slamnavWire';

export const ID_FACES = 36;
export const FACE_STALE_MS = 1000;

export type FaceBox = { x: number; y: number; w: number; h: number; s: number };
export const useFaceBoxes = create<{ view: number; faces: FaceBox[] }>(() => ({ view: 0, faces: [] }));

const FACE_PAD = 0.15;
export function drawnFace({ x, y, w, h }: FaceBox) {
  const left = Math.max(0, x - w * FACE_PAD), top = Math.max(0, y - h * FACE_PAD);
  return { left, top, width: Math.min(1, x + w * (1 + FACE_PAD)) - left, height: Math.min(1, y + h * (1 + FACE_PAD)) - top };
}

let stale: ReturnType<typeof setTimeout> | undefined;
export function applyFaceBoxes(data: ArrayBuffer, off: number) {
  const j = JSON.parse(utf8(new Uint8Array(data, off + 8)));
  const faces: FaceBox[] = (Array.isArray(j?.faces) ? j.faces : [])
    .filter((f: FaceBox) => [f?.x, f?.y, f?.w, f?.h, f?.s].every(Number.isFinite));
  clearTimeout(stale);
  if (faces.length) stale = setTimeout(() => useFaceBoxes.setState({ view: 0, faces: [] }), FACE_STALE_MS);
  else if (!useFaceBoxes.getState().faces.length) return;
  useFaceBoxes.setState({ view: faces.length ? j.view : 0, faces });
}

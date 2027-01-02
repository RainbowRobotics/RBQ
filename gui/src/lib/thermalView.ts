import { create } from 'zustand';
import { utf8 } from './slamnavWire';

export const ID_THERMAL_VIEW = 34;

export type ThermalPoint = { x: number; y: number };
export type ThermalRegion = { id: number; type: 'spot' | 'line' | 'rect' | 'ellipse'; x?: number; y?: number; w?: number; h?: number; x1?: number; y1?: number; x2?: number; y2?: number };
export type ThermalRoiValue = { id: number; type: string; pixels: number; min: number | null; avg: number | null; max: number | null };
export type ThermalView = {
  width: number; height: number;
  palette: number;
  lo: number; hi: number;
  min: number; max: number; min_point: ThermalPoint; max_point: ThermalPoint;
  regions: ThermalRegion[]; rois: ThermalRoiValue[];
};

export function parseThermalView(data: ArrayBuffer, off: number): ThermalView | null {
  const bytes = new Uint8Array(data, off + 8);
  const j = JSON.parse(utf8(bytes));
  if (!j || typeof j.width !== 'number' || !(j.width > 0) || !(j.height > 0)) return null;
  return { ...j, regions: Array.isArray(j.regions) ? j.regions : [], rois: Array.isArray(j.rois) ? j.rois : [] };
}

export const useThermalView = create<{ view: ThermalView | null; at: number }>(() => ({ view: null, at: 0 }));
export const TREND_MS = 180_000;
export const thermalTrend: { t: number; max: number; min: number }[] = [];
export const applyThermalView = (view: ThermalView | null) => {
  const now = Date.now();
  if (view && Number.isFinite(view.max) && Number.isFinite(view.min) && !(now - (thermalTrend[thermalTrend.length - 1]?.t ?? 0) < 1000)) {
    thermalTrend.push({ t: now, max: view.max, min: view.min });
    while (thermalTrend.length && now - thermalTrend[0].t > TREND_MS) thermalTrend.shift();
  }
  useThermalView.setState({ view, at: now });
};

export const ID_PTZ_FACES = 35;
export type PtzFace = { x: number; y: number; w: number; h: number; t: number | null };
export const usePtzFaces = create<{ faces: PtzFace[]; at: number }>(() => ({ faces: [], at: 0 }));
export function applyPtzFaces(data: ArrayBuffer, off: number) {
  const j = JSON.parse(utf8(new Uint8Array(data, off + 8)));
  usePtzFaces.setState({ faces: Array.isArray(j?.faces) ? j.faces : [], at: Date.now() });
}
export const faceLevel = (t: number | null): 0 | 1 | 2 | null => (t == null ? null : t >= 39 ? 2 : t >= 37.5 ? 1 : 0);
export const THERMAL_STALE_MS = 2500;

export function thermalPictureRect(boxW: number, boxH: number, w: number, h: number) {
  const pw = Math.min(boxW, Math.round((boxH * w) / h));
  const ph = Math.min(boxH, Math.round((boxW * h) / w));
  return { x: (boxW - pw) / 2, y: (boxH - ph) / 2, w: pw, h: ph };
}

export const PALETTES: { label: string; stops: [number, string][] }[] = [
  { label: '흑백', stops: [[0, '#000000'], [1, '#ffffff']] },
  { label: '아이언보우', stops: [[0, '#00000a'], [0.2, '#3c006e'], [0.4, '#a01478'], [0.6, '#e65a14'], [0.8, '#ffbe00'], [1, '#ffffe6']] },
  { label: '레인보우', stops: [[0, '#aa00ff'], [0.25, '#003cc3'], [0.5, '#7dff00'], [0.75, '#ffa000'], [1, '#ff0000']] },
  { label: '제트', stops: [[0, '#000080'], [0.25, '#0080ff'], [0.5, '#82ff7e'], [0.75, '#ff7c00'], [1, '#800000']] },
];

export const GAINS: { label: string; range: string }[] = [
  { label: '하이', range: '−20~150°' },
  { label: '로우', range: '0~550°' },
  { label: '자동', range: '' },
];

export const RANGE_STEP = 10;
const RANGE_MIN = -50, RANGE_MAX = 600;
export function stepRange(lo: number, hi: number, which: 'lo' | 'hi', dir: 1 | -1): [number, number] | null {
  const v = (which === 'lo' ? lo : hi) + dir * RANGE_STEP;
  if (which === 'lo' ? v < RANGE_MIN || v > hi - RANGE_STEP : v > RANGE_MAX || v < lo + RANGE_STEP) return null;
  return which === 'lo' ? [v, hi] : [lo, v];
}

export const deg = (v: number | null | undefined) => (v == null || !Number.isFinite(v) ? '—' : `${v.toFixed(1)}°`);

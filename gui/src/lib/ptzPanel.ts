
export type PtzError = { code: number; what: string; cmd: string; age: number };
export type PtzState = {
  online: boolean;
  rest: boolean;
  pan: number | null;
  tilt: number | null;
  zoom: number | null;
  dayNight: string | null;
  focus: string | null;
  error: PtzError | null;
};

export type PtzFetch =
  | { kind: 'ok'; state: PtzState }
  | { kind: 'gone' }
  | { kind: 'unsupported' }
  | { kind: 'error' };

const num = (v: unknown): number | null => (typeof v === 'number' && Number.isFinite(v) ? v : null);
const str = (v: unknown): string | null => (typeof v === 'string' && v ? v : null);

export function parsePtzState(o: unknown): PtzState | null {
  if (!o || typeof o !== 'object') return null;
  const j = o as Record<string, unknown>;
  const e = j.error && typeof j.error === 'object' ? (j.error as Record<string, unknown>) : null;
  return {
    online: j.online !== false,
    rest: j.rest !== false,
    pan: num(j.pan), tilt: num(j.tilt), zoom: num(j.zoom),
    dayNight: str(j.dayNight), focus: str(j.focus),
    error: e ? { code: num(e.code) ?? 0, what: str(e.what) ?? '', cmd: str(e.cmd) ?? '', age: num(e.age) ?? 0 } : null,
  };
}

export function classifyPtzState(status: number, body: unknown): PtzFetch {
  if (status === 404) return { kind: 'unsupported' };
  if (status === 503) return { kind: 'gone' };
  if (status !== 200) return { kind: 'error' };
  const state = parsePtzState(body);
  return state ? { kind: 'ok', state } : { kind: 'error' };
}

export const ERR_FRESH_S = 10;

export function ptzStatusLine(
  s: { gone: boolean; state: PtzState | null; sendFailed: boolean },
): { key: string; code?: number } | null {
  if (s.gone || s.state?.online === false) return { key: 'PTZ 연결 안 됨' };
  if (s.sendFailed) return { key: 'PTZ 명령을 보내지 못했습니다' };
  const st = s.state;
  if (!st) return null;
  if (!st.rest) return { key: '카메라 응답 없음' };
  const e = st.error;
  if (e && e.age <= ERR_FRESH_S) {
    return e.code >= 600 && e.code < 700 ? { key: '카메라가 명령을 거절했습니다({code})', code: e.code } : { key: '카메라 명령이 실패했습니다' };
  }
  return null;
}

export const FOCUS_RESEND_MS = 1000;
export const focusResendDue = (mode: number, lastAt: number, now: number) => mode !== 0 && now - lastAt >= FOCUS_RESEND_MS;

export const zoomText = (z: number) => `${z < 10 ? (Math.round(z * 10) / 10).toFixed(1) : Math.round(z)}x`;

export function dayNightKey(mode: string): string {
  const m = mode.toLowerCase();
  if (m === 'auto') return '자동';
  if (m === 'color' || m === 'day') return '주간';
  if (m === 'bw' || m === 'night' || m === 'externalbw') return '야간';
  return mode;
}

export type PtzPreset = { name: string; pan: number; tilt: number; zoom: number };
export const MAX_PRESETS = 6;
export const PRESET_NAME_MAX = 12;

export function addPreset(list: PtzPreset[], st: Pick<PtzState, 'pan' | 'tilt' | 'zoom'> | null): PtzPreset[] | null {
  if (list.length >= MAX_PRESETS || !st || st.pan == null || st.tilt == null || st.zoom == null) return null;
  const names = new Set(list.map((p) => p.name));
  let n = 1;
  while (names.has(String(n))) n++;
  return [...list, { name: String(n), pan: st.pan, tilt: st.tilt, zoom: Math.min(32, Math.max(1, st.zoom)) }];
}

export function renamePreset(list: PtzPreset[], i: number, name: string): PtzPreset[] {
  const nm = name.trim().slice(0, PRESET_NAME_MAX);
  if (!nm || !list[i]) return list;
  return list.map((p, k) => (k === i ? { ...p, name: nm } : p));
}

export const removePreset = (list: PtzPreset[], i: number): PtzPreset[] => list.filter((_, k) => k !== i);

export function boxBounds(winW: number, winH: number, ox: number, oy: number, w: number, h: number, edge: number, topMin: number) {
  const minX = Math.min(0, edge - ox);
  const maxX = Math.max(0, winW - edge - ox - w);
  const minY = Math.min(0, topMin - oy);
  const maxY = Math.max(0, winH - edge - oy - h);
  return { minX, maxX, minY, maxY };
}

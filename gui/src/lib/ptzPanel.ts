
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
  settings: boolean;
  digitalZoom: boolean | null;
  osd: boolean | null;
  model: string | null;
  firmware: string | null;
  image: boolean;
  backlight: string | null;
  defog: string | null;
  whiteBalance: string | null;
  focusMode: string | null;
  detect: string | null;
  events: number | null;
  eventActions: number | null;
  alarmSound: string | null;
  trackColor?: boolean;
  track: { status: number; box: [number, number, number, number] | null } | null;
  masks: PtzMask[] | null;
};

export type PtzMask = { n: number; x1: number; y1: number; x2: number; y2: number; zoom: number | null };
export const MAX_MASKS = 8;

export type PtzFetch =
  | { kind: 'ok'; state: PtzState }
  | { kind: 'gone' }
  | { kind: 'unsupported' }
  | { kind: 'error' };

const num = (v: unknown): number | null => (typeof v === 'number' && Number.isFinite(v) ? v : null);
const str = (v: unknown): string | null => (typeof v === 'string' && v ? v : null);
const bool = (v: unknown): boolean | null => (typeof v === 'boolean' ? v : null);
const trackOf = (st: unknown, box: unknown): PtzState['track'] => {
  if (typeof st !== 'number') return null;
  const ok = Array.isArray(box) && box.length === 4 && box.every((v) => typeof v === 'number' && Number.isFinite(v));
  return { status: st, box: ok ? (box as number[]).map((v) => v / 1000) as [number, number, number, number] : null };
};
const masksOf = (v: unknown): PtzMask[] | null => {
  if (!Array.isArray(v)) return null;
  return v.flatMap((m) => {
    if (!Array.isArray(m) || (m.length !== 5 && m.length !== 6) || !m.every((x) => typeof x === 'number' && Number.isFinite(x))) return [];
    const [n, x1, y1, x2, y2, z10 = 0] = m as number[];
    return [{ n, x1: x1 / 1000, y1: y1 / 1000, x2: x2 / 1000, y2: y2 / 1000, zoom: z10 > 0 ? z10 / 10 : null }];
  });
};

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
    settings: 'digitalZoom' in j,
    digitalZoom: bool(j.digitalZoom), osd: bool(j.osd), model: str(j.model), firmware: str(j.firmware),
    image: 'backlight' in j,
    backlight: str(j.backlight), defog: str(j.defog), whiteBalance: str(j.whiteBalance), focusMode: str(j.focusMode), detect: str(j.detect), events: num(j.events),
    eventActions: num(j.eventActions), masks: masksOf(j.masks),
    alarmSound: typeof j.alarmSound === 'string' ? j.alarmSound : null,
    ...(j.trackColor === 1 ? { trackColor: true } : {}),
    track: trackOf(j.trackStatus, j.trackBox),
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


export function osdTitle(name: string): string {
  const t = name.replace(/[^A-Za-z0-9 ._-]/g, '').trim().slice(0, 17).trim();
  return t || 'RBQ';
}

export function osdTitleInts(title: string): number[] {
  const b = new Uint8Array(20);
  for (let i = 0; i < Math.min(title.length, 19); i++) b[i] = title.charCodeAt(i) & 0x7f;
  const dv = new DataView(b.buffer);
  return [0, 1, 2, 3, 4].map((k) => dv.getInt32(k * 4, true));
}

export const TOGGLE_PENDING_MS = 3000;
export const shownToggle = (reported: boolean | null, pending: { v: boolean; at: number } | null, now: number): boolean | null =>
  pending && now - pending.at < TOGGLE_PENDING_MS ? pending.v : reported;

export const zoomText = (z: number) => `${z < 10 ? (Math.round(z * 10) / 10).toFixed(1) : Math.round(z)}x`;

export function dayNightKey(mode: string): string {
  const m = mode.toLowerCase();
  if (m === 'auto') return '자동';
  if (m === 'color' || m === 'day') return '주간';
  if (m === 'bw' || m === 'night' || m === 'externalbw') return '야간';
  return mode;
}

export type PtzPreset = { name: string; pan: number; tilt: number; zoom: number };
export const MAX_PRESETS = 12;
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

export function movePreset(list: PtzPreset[], i: number, d: -1 | 1): PtzPreset[] {
  const j = i + d;
  if (i < 0 || i >= list.length || j < 0 || j >= list.length) return list;
  const out = list.slice();
  [out[i], out[j]] = [out[j], out[i]];
  return out;
}

export function presetSummary(p: PtzPreset): string {
  const deg = (r: number) => Math.round(Math.abs((r * 180) / Math.PI));
  const pd = deg(p.pan), td = deg(p.tilt);
  const pan = pd === 0 ? '0°' : `${p.pan > 0 ? '◀' : '▶'}${pd}°`;
  const tilt = td === 0 ? '0°' : `${p.tilt > 0 ? '▲' : '▼'}${td}°`;
  return `${pan} ${tilt} · ${zoomText(p.zoom)}`;
}

export function boxBounds(winW: number, winH: number, ox: number, oy: number, w: number, h: number, edge: number, topMin: number) {
  const minX = Math.min(0, edge - ox);
  const maxX = Math.max(0, winW - edge - ox - w);
  const minY = Math.min(0, topMin - oy);
  const maxY = Math.max(0, winH - edge - oy - h);
  return { minX, maxX, minY, maxY };
}

export type SideBlock = { side: 'left' | 'right'; edge: number; top: number; bottom: number };
export type BarRange = ReturnType<typeof boxBounds> & { blocks: { left: boolean; at: number; from: number; to: number }[] };

export function barRange(b: ReturnType<typeof boxBounds>, winW: number, winH: number, ox: number, oy: number, w: number, h: number, gap: number, bottomUp: number, blocks: SideBlock[]): BarRange {
  return {
    ...b,
    maxY: Math.min(b.maxY, Math.max(0, winH - bottomUp - gap - h - oy)),
    blocks: blocks.map((k) => ({
      left: k.side === 'left',
      at: k.side === 'left' ? Math.min(0, k.edge + gap - ox) : Math.max(0, winW - k.edge - gap - w - ox),
      from: k.top - gap - h - oy, to: k.bottom + gap - oy,
    })),
  };
}
export function clampBar(b: BarRange, x: number, y: number) {
  'worklet';
  const cy = Math.min(b.maxY, Math.max(b.minY, y));
  let lo = b.minX, hi = b.maxX;
  for (const k of b.blocks) {
    if (cy <= k.from || cy >= k.to) continue;
    if (k.left) lo = Math.max(lo, k.at); else hi = Math.min(hi, k.at);
  }
  return { x: Math.min(hi, Math.max(lo, x)), y: cy };
}

export function sideDockUp(winW: number, barW: number, docks: { edge: number; up: number }[]) {
  const side = (winW - barW) / 2;
  return Math.max(0, ...docks.map((d) => (d.edge + 8 > side ? d.up : 0)));
}


export const WB_MODES = ['ATW', 'Indoor', 'Outdoor'] as const;
export const backlightOn = (v: string | null): boolean | null => (v == null ? null : v === 'WDR');
export const defogOn = (v: string | null): boolean | null => (v == null ? null : v !== 'Off');
export const wbIndex = (v: string | null): number => (v == null ? -1 : (WB_MODES as readonly string[]).indexOf(v));
export const DETECT_KEYS = ['motion', 'face', 'faceMark', 'tamper', 'defocus'] as const;
export type DetectKey = (typeof DETECT_KEYS)[number];
export function detectOn(detect: string | null, k: DetectKey): boolean | null {
  const ch = detect?.[DETECT_KEYS.indexOf(k)];
  return ch === '1' ? true : ch === '0' ? false : null;
}
const EVENT_BITS = [['motion', 1], ['face', 2], ['tamper', 4], ['defocus', 8], ['audio', 16], ['fog', 32]] as const;
export type EventKey = (typeof EVENT_BITS)[number][0];
export function eventChips(bits: number | null, moving: boolean): EventKey[] {
  if (bits == null || bits <= 0) return [];
  return EVENT_BITS.filter(([k, b]) => (bits & b) !== 0 && !(moving && (k === 'motion' || k === 'tamper' || k === 'defocus'))).map(([k]) => k);
}
export function imageInts(change: { backlight?: boolean; defog?: boolean; wb?: number; autoFocus?: boolean; detect?: Partial<Record<DetectKey, boolean>> }): number[] {
  const base = [
    change.backlight == null ? -1 : change.backlight ? 1 : 0,
    change.defog == null ? -1 : change.defog ? 1 : 0,
    change.wb == null || change.wb < 0 || change.wb >= WB_MODES.length ? -1 : change.wb,
    change.autoFocus == null ? 0 : change.autoFocus ? 2 : 1,
  ];
  const d = change.detect;
  return d ? [...base, ...DETECT_KEYS.map((k) => (d[k] == null ? 0 : d[k] ? 2 : 1))] : base;
}
export const autoFocusOn = (v: string | null): boolean | null => (v == null ? null : v !== 'Manual');

export function maskReq(op: { add: [number, number, number, number] } | { remove: number }): { ints: number[]; floats: number[] } {
  const leave = [-1, -1, -1, 0, 0, 0, 0, 0, 0];
  if ('remove' in op) return { ints: [...leave, 2], floats: [op.remove] };
  const c = (v: number) => Math.min(1, Math.max(0, v));
  const [ax, ay, bx, by] = op.add.map(c);
  return { ints: [...leave, 1], floats: [Math.min(ax, bx), Math.min(ay, by), Math.max(ax, bx), Math.max(ay, by)] };
}

export function maskLabel(m: PtzMask): { key: string; n: number; z: string } {
  return m.zoom == null ? { key: '가림 {n}', n: m.n, z: '' } : { key: '가림 {n} · {z}배에서 그림', n: m.n, z: String(Math.round(m.zoom * 10) / 10) };
}
export const maskOnScreen = (m: PtzMask): boolean => m.x2 - m.x1 > 0.002 && m.y2 - m.y1 > 0.002;

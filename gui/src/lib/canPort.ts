export const CAN_BITRATES = [125000, 250000, 500000, 1000000] as const;
export const CAN_DBITRATES = [1000000, 2000000, 4000000, 5000000] as const;
export const CAN_RESTART_MS = 100;

export type CanPortForm = { fd: boolean; bitrate: number; dbitrate: number; restart: boolean };
export const CAN_FORM_DEFAULT: CanPortForm = { fd: false, bitrate: 500000, dbitrate: 2000000, restart: true };

export type CanPortState = {
  enabled: boolean; fd: boolean; bitrate: number; dbitrate: number; restartMs: number;
  active: boolean; linkOk: boolean; pending: boolean;
  reject: number;
  busState: number;
  tec: number; rec: number; rx: number; tx: number; err: number; busOff: number; rxDropped: number; txDropped: number;
};
export type CanFrameRow = { tMs: number; tx: boolean; id: number; eff: boolean; fd: boolean; data: number[] };

const num = (v: unknown): number | null => (typeof v === 'number' && Number.isFinite(v) ? v : null);

export function normalizeCanPort(resp: unknown): { st: CanPortState; frames: CanFrameRow[] | null } | null {
  const p = (resp as { can_port?: Record<string, unknown> } | null)?.can_port;
  if (!p || typeof p.enabled !== 'boolean' || typeof p.active !== 'boolean') return null;
  const n = (k: string) => num(p[k]) ?? 0;
  const st: CanPortState = {
    enabled: p.enabled, fd: p.fd === true, bitrate: n('bitrate'), dbitrate: n('dbitrate'), restartMs: n('restart_ms'),
    active: p.active, linkOk: p.link_ok === true, pending: p.pending === true, reject: n('reject'), busState: n('bus_state'),
    tec: n('tec'), rec: n('rec'), rx: n('rx'), tx: n('tx'), err: n('err'), busOff: n('bus_off'), rxDropped: n('rx_dropped'), txDropped: n('tx_dropped'),
  };
  const raw = (resp as { frames?: unknown }).frames;
  const frames = Array.isArray(raw)
    ? raw.flatMap((f): CanFrameRow[] => {
        const id = num(f?.id); const tMs = num(f?.t_ms);
        if (id === null || tMs === null || !Array.isArray(f?.data)) return [];
        return [{ tMs, tx: f.tx === true, id, eff: f.eff === true, fd: f.fd === true, data: f.data.filter((b: unknown) => num(b) !== null) }];
      })
    : null;
  return { st, frames };
}

export function formOf(st: CanPortState): CanPortForm {
  if (!(CAN_BITRATES as readonly number[]).includes(st.bitrate)) return CAN_FORM_DEFAULT;
  return {
    fd: st.fd, bitrate: st.bitrate, restart: st.restartMs > 0,
    dbitrate: (CAN_DBITRATES as readonly number[]).includes(st.dbitrate) ? st.dbitrate : Math.max(CAN_FORM_DEFAULT.dbitrate, st.bitrate),
  };
}

export function canPutBody(enabled: boolean, f: CanPortForm) {
  return { enabled, fd: f.fd, bitrate: f.bitrate, dbitrate: f.fd ? Math.max(f.dbitrate, f.bitrate) : 0, restart_ms: f.restart ? CAN_RESTART_MS : 0 };
}

export function parseCanId(s: string, eff: boolean): number | null {
  const m = /^(?:0x)?([0-9a-f]{1,8})$/i.exec(s.trim());
  if (!m) return null;
  const v = parseInt(m[1], 16);
  return v <= (eff ? 0x1fffffff : 0x7ff) ? v : null;
}

const FD_LENS = [12, 16, 20, 24, 32, 48, 64];
export function parseCanData(s: string, fd: boolean): number[] | null {
  const parts = s.trim().split(/[\s,]+/).filter(Boolean);
  if (parts.some((p) => !/^[0-9a-f]{1,2}$/i.test(p))) return null;
  if (parts.length > 8 && !(fd && FD_LENS.includes(parts.length))) return null;
  return parts.map((p) => parseInt(p, 16));
}

export const hex2 = (b: number) => b.toString(16).toUpperCase().padStart(2, '0');
export const canIdText = (id: number, eff: boolean) => id.toString(16).toUpperCase().padStart(eff ? 8 : 3, '0');
export const bitrateText = (b: number) => (b >= 1000000 ? `${b / 1000000} Mbps` : `${b / 1000} kbps`);

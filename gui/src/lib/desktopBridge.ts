import type { Ipv4Setting } from '@/lib/staticIp';

type ElectronBridge = {
  emit: (event: string, payload: unknown) => void;
  listen: (event: string, cb: (payload: unknown) => void) => () => void;
};
function electronBridge(): ElectronBridge | undefined {
  return typeof window !== 'undefined' ? (window as unknown as { rbqDesktop?: ElectronBridge }).rbqDesktop : undefined;
}

export function isDesktop(): boolean {
  return !!electronBridge();
}

export const onWindows = typeof navigator !== 'undefined' && /Windows/i.test(navigator.userAgent);

let restartProxySeq = 0;

export async function restartProxy(ip: string, visionIp?: string): Promise<void> {
  if (!isDesktop()) return;
  const seq = ++restartProxySeq;
  const { emit, listen } = await desktopEvents();
  if (seq !== restartProxySeq) return;
  let resolveReady: () => void;
  const ready = new Promise<void>((r) => {
    resolveReady = r;
  });
  const unlisten = await listen<{ running?: boolean }>('proxy-status', (p) => {
    if (p?.running) resolveReady();
  });
  try {
    if (seq !== restartProxySeq) return;
    await emit('restart-proxy', { ip, visionIp: (visionIp ?? '').trim() });
    await Promise.race([ready, new Promise<void>((r) => setTimeout(r, 30000))]);
  } finally {
    unlisten();
  }
}


export type WifiNetwork = { ssid: string; signal: number; secured: boolean; saved?: boolean; active: boolean; ip?: string; ipMode?: 'auto' | 'manual' };

type EventTransport = {
  listen: <T>(event: string, cb: (payload: T) => void) => Promise<() => void>;
  emit: (event: string, payload: unknown) => Promise<void>;
};

type WifiResult<T> = { reqId: string; ok: boolean; data?: T; error?: string };

const SESSION_TAG = Date.now().toString(36);
let reqSeq = 0;
function nextReqId(): string {
  return `wifi-${SESSION_TAG}-${++reqSeq}`;
}

export async function requestOnce<T>(
  tx: EventTransport,
  reqEvent: string,
  resultEvent: string,
  payload: Record<string, unknown>,
  timeoutMs: number,
): Promise<T> {
  const reqId = nextReqId();
  let settle!: { resolve: (v: T) => void; reject: (e: Error) => void };
  const result = new Promise<T>((resolve, reject) => {
    settle = { resolve, reject };
  });
  const unlisten = await tx.listen<WifiResult<T>>(resultEvent, (p) => {
    if (!p || p.reqId !== reqId) return;
    if (p.ok) settle.resolve(p.data as T);
    else settle.reject(new Error(p.error || 'WiFi 명령 실패'));
  });
  const timer = setTimeout(() => settle.reject(new Error('WiFi 응답 없음 — 다시 시도하세요')), timeoutMs);
  try {
    await tx.emit(reqEvent, { ...payload, reqId });
    return await result;
  } finally {
    clearTimeout(timer);
    unlisten();
  }
}

export function sortAndDedup(nets: WifiNetwork[]): WifiNetwork[] {
  const best = new Map<string, WifiNetwork>();
  for (const n of nets) {
    const prev = best.get(n.ssid);
    const active = n.active || (prev?.active ?? false);
    if (!prev || n.signal > prev.signal) best.set(n.ssid, { ...n, active });
    else if (active !== prev.active) best.set(n.ssid, { ...prev, active });
  }
  return [...best.values()].sort((a, b) => b.signal - a.signal);
}

export async function desktopEvents(): Promise<EventTransport> {
  const eb = electronBridge();
  if (!eb) throw new Error('desktop shell not available');
  return {
    listen: async (event, cb) => eb.listen(event, (p) => cb(p as never)),
    emit: async (event, payload) => eb.emit(event, payload),
  };
}

export async function setUiZoom(scale: number | null): Promise<void> {
  if (!isDesktop()) return;
  const tx = await desktopEvents();
  await tx.emit('ui-zoom', { scale });
}

export async function quitApp(): Promise<void> {
  if (!isDesktop()) return;
  const tx = await desktopEvents();
  await tx.emit('app-quit', {});
}

export async function wifiScan(want?: string): Promise<WifiNetwork[]> {
  if (!isDesktop()) return [];
  const tx = await desktopEvents();
  const raw = await requestOnce<WifiNetwork[]>(tx, 'wifi-scan', 'wifi-scan-result', { want }, 25000);
  return sortAndDedup(raw);
}

export async function wifiConnect(ssid: string, password?: string, ip?: Ipv4Setting): Promise<void> {
  if (!isDesktop()) throw new Error('데스크탑에서만 WiFi 연결을 지원합니다');
  const tx = await desktopEvents();
  await requestOnce<null>(tx, 'wifi-connect', 'wifi-connect-result', { ssid, password: password ?? null, ip: ip ?? null }, ip ? 100000 : 40000);
}

export async function wifiPin(keep: string, others: string[]): Promise<void> {
  if (!isDesktop()) return;
  const tx = await desktopEvents();
  await requestOnce<null>(tx, 'wifi-pin', 'wifi-pin-result', { keep, others }, 10000);
}

export async function wifiCurrent(): Promise<WifiNetwork | null> {
  if (!isDesktop()) return null;
  const tx = await desktopEvents();
  return await requestOnce<WifiNetwork | null>(tx, 'wifi-current', 'wifi-current-result', {}, 5000);
}

export async function toggleFullscreen(): Promise<void> {
  if (!isDesktop()) return;
  const tx = await desktopEvents();
  await tx.emit('toggle-fullscreen', {});
}

export async function setFullscreen(full: boolean): Promise<void> {
  if (!isDesktop()) return;
  const tx = await desktopEvents();
  await tx.emit('set-fullscreen', { full });
}

export function onFullscreenChange(cb: (full: boolean) => void): () => void {
  if (!isDesktop()) return () => {};
  let off: (() => void) | null = null;
  let gone = false;
  void desktopEvents().then(async (tx) => {
    const u = await tx.listen<{ full?: boolean }>('fullscreen-state', (p) => cb(!!p?.full));
    if (gone) { u(); return; }
    off = u;
    await tx.emit('request-fullscreen-state', {});
  }).catch(() => {});
  return () => { gone = true; off?.(); };
}

export function installFullscreenHotkey(): () => void {
  if (!isDesktop() || typeof window === 'undefined') return () => {};
  const onKey = (e: KeyboardEvent) => {
    if (e.key !== 'F11') return;
    e.preventDefault();
    void toggleFullscreen();
  };
  window.addEventListener('keydown', onKey);
  return () => window.removeEventListener('keydown', onKey);
}

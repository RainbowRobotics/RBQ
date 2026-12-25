export type TimeSync = {
  supported: boolean;
  enabled: boolean;
  synchronized: boolean;
};

export function normalizeTimeSync(raw: unknown): TimeSync | null {
  const r = (raw as { time_sync?: Record<string, unknown> } | null)?.time_sync;
  if (!r || typeof r.enabled !== 'boolean') return null;
  return { supported: r.supported === true, enabled: r.enabled, synchronized: r.synchronized === true };
}

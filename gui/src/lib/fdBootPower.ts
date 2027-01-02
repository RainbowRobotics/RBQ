
export type FdBootPower = ReadonlyMap<number, boolean>;

export function normalizeFdBootPower(raw: unknown): FdBootPower | null {
  const ports = (raw as { pdu_fd_boot?: { ports?: unknown } } | null)?.pdu_fd_boot?.ports;
  if (!Array.isArray(ports)) return null;
  return new Map(ports.filter((p) => typeof p?.index === 'number' && typeof p?.pull_up === 'boolean').map((p) => [p.index, p.pull_up]));
}

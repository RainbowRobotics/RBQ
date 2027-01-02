
export type Ipv4Setting = { mode: 'auto' } | { mode: 'manual'; address: string; prefix: number; gateway?: string };

const OCTET = /^(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)$/;
export const isIPv4 = (s: string) => { const p = s.split('.'); return p.length === 4 && p.every((o) => OCTET.test(o)); };
const toInt = (s: string) => s.split('.').reduce((n, o) => n * 256 + Number(o), 0);
const toStr = (n: number) => [24, 16, 8, 0].map((b) => (n >>> b) & 255).join('.');

export function maskToPrefix(mask: string): number | null {
  if (!isIPv4(mask)) return null;
  const n = toInt(mask);
  for (let p = 0; p <= 32; p++) if (prefixToInt(p) === n) return p;
  return null;
}
const prefixToInt = (p: number) => (p === 0 ? 0 : (0xffffffff << (32 - p)) >>> 0);
export const prefixToMask = (p: number) => toStr(prefixToInt(p));

const PRIVATE = /^(10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.)/;
export const isPrivateIPv4 = (s: string | null | undefined) => !!s && isIPv4(s) && PRIVATE.test(s);

export function suggestStaticIp(robotIp: string | null | undefined, seed = ''): { address: string; mask: string; gateway: string } {
  const base = isPrivateIPv4(robotIp) ? robotIp!.split('.').slice(0, 3).join('.') : '192.168.0';
  let h = 0;
  for (const ch of seed) h = (h * 31 + ch.charCodeAt(0)) >>> 0;
  let host = 50 + (h % 50);
  if (robotIp?.endsWith(`.${host}`)) host = host === 99 ? 50 : host + 1;
  return { address: `${base}.${host}`, mask: '255.255.255.0', gateway: `${base}.1` };
}

export function sameNet(a: string, b: string, mask: string): boolean | null {
  const p = maskToPrefix(mask.trim());
  if (!isIPv4(a.trim()) || !isIPv4(b) || p === null) return null;
  return ((toInt(a.trim()) ^ toInt(b)) & prefixToInt(p)) >>> 0 === 0;
}

export function checkStaticIp(address: string, mask: string, gateway: string): { error: string } | { ok: Ipv4Setting } {
  const a = address.trim(), m = mask.trim(), g = gateway.trim();
  if (!isIPv4(a)) return { error: 'IP 주소가 올바르지 않습니다 (예: 192.168.0.50)' };
  const prefix = maskToPrefix(m);
  if (prefix === null || prefix < 8 || prefix > 30) return { error: '서브넷 마스크가 올바르지 않습니다 (보통 255.255.255.0)' };
  const net = (toInt(a) & prefixToInt(prefix)) >>> 0;
  const bcast = (net | (~prefixToInt(prefix) >>> 0)) >>> 0;
  if (toInt(a) === net || toInt(a) === bcast) return { error: '그 IP 는 망 주소라 쓸 수 없습니다 — 끝자리를 바꾸세요' };
  if (g) {
    if (!isIPv4(g)) return { error: '게이트웨이가 올바르지 않습니다 (보통 192.168.0.1)' };
    if (((toInt(g) & prefixToInt(prefix)) >>> 0) !== net) return { error: '게이트웨이가 IP 와 다른 망입니다' };
    if (g === a) return { error: 'IP 와 게이트웨이가 같습니다' };
  }
  return { ok: { mode: 'manual', address: a, prefix, ...(g ? { gateway: g } : {}) } };
}

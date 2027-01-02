import type { RobotLink } from './lanAutoConnect';

export async function robotLink(ip: string): Promise<RobotLink> {
  try {
    const r = await fetch(`/robot-link?ip=${encodeURIComponent(ip)}`);
    if (!r.ok) return 'unknown';
    const j = (await r.json()) as { link?: unknown };
    return j.link === 'wired' || j.link === 'wifi' ? j.link : 'unknown';
  } catch { return 'unknown'; }
}

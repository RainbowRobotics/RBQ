import { robotAuth } from './auth';
import { fetchResuming } from './fetchResuming';
import { MEDIA_ROOT, restBase, robotFetch, viaRemote, type MediaKind } from './rest';

const route = (kind: MediaKind, path: string) => `${MEDIA_ROOT[kind]}/file?path=${encodeURIComponent(path)}`;

export const fetchRobotMedia = (ip: string, kind: MediaKind, path: string, opts: Parameters<typeof fetchResuming>[1]) =>
  fetchResuming((h, signal) => robotFetch(restBase(ip) + route(kind, path), { headers: { ...robotAuth(), ...h }, signal }, 0), opts);

export async function mediaTicket(kind: MediaKind, path: string): Promise<string | null> {
  if (viaRemote()) return null;
  try {
    const res = await fetch('/media-ticket', {
      method: 'POST', headers: { 'Content-Type': 'application/json', ...robotAuth() }, body: JSON.stringify({ path: route(kind, path) }),
    });
    return res.ok ? ((await res.json()) as { url?: string }).url ?? null : null;
  } catch { return null; }
}

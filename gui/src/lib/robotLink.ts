import type { RobotLink } from './lanAutoConnect';

export async function robotLink(ip: string): Promise<RobotLink> {
  try {
    const NetInfo = (await import('@react-native-community/netinfo')).default;
    const st = await NetInfo.fetch();
    if (st.type === 'wifi') return 'wifi';
    const own = (st.details as { ipAddress?: string } | null)?.ipAddress ?? '';
    const net = ip.split('.').slice(0, 3).join('.');
    return st.type === 'ethernet' && st.isConnected && own.startsWith(`${net}.`) ? 'wired' : 'unknown';
  } catch { return 'unknown'; }
}

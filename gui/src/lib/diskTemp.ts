import type { SystemInfo } from '@/types/robot';

type Disk = NonNullable<SystemInfo['disks']>[number];

export function diskTemp(d?: Disk): { text: string; hot: boolean } | null {
  if (d?.temp_c == null) return null;
  const limit = d.temp_high ?? d.temp_crit;
  return { text: `${Math.round(d.temp_c)} °C`, hot: limit != null && d.temp_c >= limit - 10 };
}

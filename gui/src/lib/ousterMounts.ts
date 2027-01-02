import { useEffect, useMemo, useState } from 'react';
import { INI_SOURCES } from './iniSetting';
import { parseHalTf, type Mat4 } from './mountTf';
import { SLOTS, attachedOusterSlots, val } from './robotTf';
import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';

export type OusterMount = { slot: number; tf: Mat4 };

const cache = new Map<string, Promise<OusterMount[]>>();

async function read(ip: string): Promise<OusterMount[]> {
  const hal = INI_SOURCES.find((x) => x.key === 'hal');
  if (!hal) return [];
  const f = await hal.get(ip);
  const out: OusterMount[] = [];
  for (const i of SLOTS) {
    if (val(f, `SENSOR_${i}`, 'SensorType') !== '5' || val(f, `SENSOR_${i}`, 'Enabled') !== 'true') continue;
    const m = parseHalTf(val(f, 'CALIB', `TF_SENSOR${i}`)?.replace(/"/g, ''));
    if (m) out.push({ slot: i, tf: m });
  }
  return out;
}

export function useOusterMounts(enabled: boolean): Mat4[] {
  const ip = useRobot((s) => s.ip);
  const conn = useRobot((s) => s.conn);
  const attached = useTelemetry((s) => attachedOusterSlots(s.sensors).join(','));
  const [mounts, setMounts] = useState<OusterMount[]>([]);
  useEffect(() => {
    if (conn !== 'connected') { cache.delete(ip); setMounts([]); return; }
    setMounts([]);
    if (!enabled) return;
    let alive = true;
    let p = cache.get(ip);
    if (!p) {
      p = read(ip);
      cache.set(ip, p);
      p.catch(() => cache.delete(ip));
    }
    p.then((m) => { if (alive) setMounts(m); }, () => { if (alive) setMounts([]); });
    return () => { alive = false; };
  }, [ip, conn, enabled]);
  return useMemo(() => {
    const on = attached.split(',');
    return mounts.filter((m) => on.includes(String(m.slot))).map((m) => m.tf);
  }, [mounts, attached]);
}

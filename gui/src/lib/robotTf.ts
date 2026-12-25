import type { IniFile, IniSection } from './iniSetting';
import type { SensorState } from './sensorState';
import {
  lidarTf, rearDz, parseHalTf, toHalTf, sameTf, movedImu, type LivoxModel, type StackBox,
} from './mountTf';

export const SLOTS = [11, 12] as const;
const TYPE_LIVOX = '4', TYPE_OUSTER = '5';

export function attachedOusterSlots(sensors: SensorState[] | undefined): number[] {
  return SLOTS.filter((i) => { const s = sensors?.[i]; return !!s && /^OS[01]$/.test(s.name) && s.connected; });
}

export const val = (f: IniFile | null, sec: string, key: string) =>
  f?.sections.find((s) => s.name === sec)?.keys.find((k) => k.key === key)?.value;

export type Plan = {
  idx: number; ouster: boolean; front: boolean; enabled: boolean;
  cur?: string; next: string; changes: { key: string; from?: string; to: string }[];
};

export function planOf(f: IniFile | null, boxes: StackBox[], models: Record<number, LivoxModel>): Plan[] {
  const dz = rearDz(boxes);
  const out: Plan[] = [];
  for (const idx of SLOTS) {
    const type = val(f, `SENSOR_${idx}`, 'SensorType');
    if (type !== TYPE_LIVOX && type !== TYPE_OUSTER) continue;
    const ouster = type === TYPE_OUSTER;
    const front = !ouster && idx === 11;
    const model = models[idx] ?? 'mid360';
    const tf = lidarTf(ouster ? 'os1' : model, front, dz);
    const cur = val(f, 'CALIB', `TF_SENSOR${idx}`);
    const next = toHalTf(tf);
    const changes: Plan['changes'] = [];
    if (!sameTf(parseHalTf(cur), tf)) changes.push({ key: `TF_SENSOR${idx}`, from: cur, to: next });
    if (!ouster) {
      const imuKey = `TF_SENSOR_IMU_${idx}`, imuCur = val(f, 'CALIB', imuKey);
      const imu = movedImu(cur, imuCur, tf, model, front);
      if (imu && !sameTf(parseHalTf(imuCur), parseHalTf(imu))) changes.push({ key: imuKey, from: imuCur, to: imu });
    }
    out.push({ idx, ouster, front, enabled: val(f, `SENSOR_${idx}`, 'Enabled') === 'true', cur, next, changes });
  }
  return out;
}

export function patchCalib(sections: IniSection[], changes: { key: string; to: string }[]): IniSection[] {
  const has = sections.some((s) => s.name === 'CALIB');
  const base = has ? sections : [...sections, { name: 'CALIB', keys: [] }];
  return base.map((s) => {
    if (s.name !== 'CALIB') return s;
    const keys = s.keys.map((k) => ({ key: k.key, value: changes.find((c) => c.key === k.key)?.to ?? k.value }));
    for (const c of changes) if (!keys.some((k) => k.key === c.key)) keys.push({ key: c.key, value: c.to });
    return { name: s.name, keys };
  });
}

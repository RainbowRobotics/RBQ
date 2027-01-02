import { describe, it, expect } from 'vitest';
import { existsSync, readFileSync } from 'fs';
import { resolve } from 'path';
import { planOf, patchCalib, val } from './robotTf';
import { stackOf, parseHalTf, sameTf, LIDAR_TF, PC_H } from './mountTf';
import type { IniFile } from './iniSetting';
import type { PayloadRow } from './payload';

function iniOf(text: string): IniFile {
  const sections: IniFile['sections'] = [];
  for (const line of text.split('\n')) {
    const h = line.match(/^\[(.+)\]\s*$/);
    if (h) { sections.push({ name: h[1], keys: [] }); continue; }
    const kv = line.match(/^([^=;#]+)=(.*)$/);
    if (kv && sections.length) sections[sections.length - 1].keys.push({ key: kv[1].trim(), value: kv[2].replace(/^"|"$/g, '') });
  }
  return { sections, path: 'config.ini', timestamp: '' };
}
const HAL_INI = resolve(__dirname, '../../../configs/HAL/config.ini');
const HAVE_HAL = existsSync(HAL_INI);
const REPO = iniOf(HAVE_HAL ? readFileSync(HAL_INI, 'utf8') : '');
const row = (name: string): PayloadRow => ({
  id: 0, name, label: name, isCustom: false, enabled: true, mass: 1, x: 0, y: 0, z: 0,
  defaultMass: 1, defaultX: 0, defaultY: 0, defaultZ: 0,
});
const MID = { 11: 'mid360', 12: 'mid360' } as const;

describe('planOf — 저장소 HAL config.ini', () => {
  it.skipIf(!HAVE_HAL)('SENSOR_11·12 가 Livox 앞·뒤로 잡힌다', () => {
    const p = planOf(REPO, stackOf([], { version: 'v12' }), MID);
    expect(p.map((x) => [x.idx, x.ouster, x.front])).toEqual([[11, false, true], [12, false, false]]);
  });
  it.skipIf(!HAVE_HAL)('뒤판에 PC 를 얹으면 뒤 LiDAR 와 그 IMU 가 같은 높이만큼 오른다', () => {
    const p = planOf(REPO, stackOf([row('UPC_OUTER')], { version: 'v12' }), MID);
    const rear = p.find((x) => x.idx === 12)!;
    expect(parseHalTf(rear.next)![2][3]).toBeCloseTo(LIDAR_TF.mid360.rear[2][3] + PC_H, 6);
    const imuName = 'TF_SENSOR_IMU_12';
    const imu = rear.changes.find((x) => x.key === imuName)!;
    const dz = parseHalTf(imu.to)![2][3] - parseHalTf(val(REPO, 'CALIB', imuName))![2][3];
    const lidarDz = parseHalTf(rear.next)![2][3] - parseHalTf(val(REPO, 'CALIB', 'TF_SENSOR12'))![2][3];
    expect(dz).toBeCloseTo(lidarDz, 6);
  });
  it.skipIf(!HAVE_HAL)('계산값을 넣은 파일은 다시 계산해도 바뀔 것이 없다', () => {
    const boxes = stackOf([row('GPS_MODULE')], { version: 'v3' });
    const changes = planOf(REPO, boxes, MID).flatMap((x) => x.changes);
    const after = { ...REPO, sections: patchCalib(REPO.sections, changes) };
    expect(planOf(after, boxes, MID).flatMap((x) => x.changes)).toEqual([]);
    expect(after.sections.map((s) => [s.name, s.keys.length])).toEqual(REPO.sections.map((s) => [s.name, s.keys.length]));
    expect(sameTf(parseHalTf(val(after, 'CALIB', 'TF_SENSOR12')), LIDAR_TF.mid360.rear)).toBe(true);
  });
  it('Ouster 칸은 칸 번호와 무관하게 뒤판 OS1 — IMU 키는 없다', () => {
    const f = iniOf('[SENSOR_11]\nSensorType=5\nEnabled=true\n[CALIB]\nTF_SENSOR11="0,0,0,0,0,0"\n');
    const p = planOf(f, stackOf([], { version: 'v12' }), MID);
    expect(p).toHaveLength(1);
    expect(p[0].ouster).toBe(true);
    expect(p[0].changes.map((x) => x.key)).toEqual(['TF_SENSOR11']);
    expect(sameTf(parseHalTf(p[0].next), LIDAR_TF.os1)).toBe(true);
  });
  it('[CALIB] 에 없는 키는 더한다', () => {
    const out = patchCalib([{ name: 'MAIN', keys: [] }], [{ key: 'TF_SENSOR11', to: '1,0,0,0,0,0' }]);
    expect(out).toEqual([{ name: 'MAIN', keys: [] }, { name: 'CALIB', keys: [{ key: 'TF_SENSOR11', value: '1,0,0,0,0,0' }] }]);
  });
});

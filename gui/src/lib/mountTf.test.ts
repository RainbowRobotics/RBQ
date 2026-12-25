import { describe, it, expect } from 'vitest';
import {
  stackOf, rearDz, lidarTf, restack, defaultCom, parseHalTf, toHalTf, sameTf, guessLivoxModel,
  housingOf, movedImu, LIDAR_TF, COMM_H, PC_H,
} from './mountTf';
import type { PayloadRow } from './payload';

const row = (name: string, enabled: boolean, z = 0, defaultZ = z): PayloadRow => ({
  id: name.length, name, label: name, isCustom: false, enabled, mass: enabled ? 1 : 0,
  x: 0, y: 0, z, defaultMass: 1, defaultX: 0, defaultY: 0, defaultZ,
});

describe('stackOf / rearDz — 매뉴얼 계산기(LidarTfPicker)와 같은 높이', () => {
  it('버전 1·2 + 모듈 없음 = 기준(0)', () => {
    const b = stackOf([], { version: 'v12' });
    expect(b.map((x) => x.key)).toEqual(['comm']);
    expect(rearDz(b)).toBeCloseTo(0, 9);
  });
  it('버전 3 은 통신 모듈이 몸통 안 — −35.1 mm', () => {
    expect(rearDz(stackOf([], { version: 'v3' }))).toBeCloseTo(-COMM_H, 9);
  });
  it('모듈 슬롯으로 함을 쌓는다 — PC 는 맨 위', () => {
    const rows = [row('UPC_OUTER', true), row('GPS_MODULE', true), row('SWITCH_HUB', true)];
    const b = stackOf(rows, { version: 'v12' });
    expect(b.map((x) => x.key)).toEqual(['comm', 'gps', 'hub', 'pc']);
    expect(b[3].z0).toBeCloseTo(0.069 + 3 * COMM_H, 9);
    expect(rearDz(b)).toBeCloseTo(2 * COMM_H + PC_H, 9);
  });
  it('PC 함만이면 PC 바닥(0.0683)부터 — 스토어와 같다', () => {
    expect(stackOf([row('UPC_OUTER', true)], { version: 'v3' })[0].z0).toBe(0.0683);
  });
  it('LTE 는 통신 모듈 함 위에 한 칸 더 — 버전 3 은 뒤판 바닥에', () => {
    const rows = [row('LTE_5G', true)];
    expect(stackOf(rows, { version: 'v12' })).toEqual([
      { key: 'comm', slot: null, z0: 0.069, h: COMM_H },
      { key: 'comm', slot: 'LTE_5G', z0: 0.069 + COMM_H, h: COMM_H },
    ]);
    expect(stackOf(rows, { version: 'v3' })).toEqual([{ key: 'comm', slot: 'LTE_5G', z0: 0.069, h: COMM_H }]);
  });
});

describe('lidarTf', () => {
  it('앞은 쌓기와 무관, 뒤·OS1 은 z 만 옮긴다', () => {
    expect(lidarTf('mid360', true, 0.1)).toEqual(LIDAR_TF.mid360.front);
    expect(lidarTf('mid360s', false, 0.0607)[2][3]).toBeCloseTo(0.17578 + 0.0607, 9);
    expect(lidarTf('os1', false, -COMM_H)[2][3]).toBeCloseTo(0.13685 - COMM_H, 9);
    expect(LIDAR_TF.os1[2][3]).toBe(0.13685);
  });
});

describe('restack', () => {
  it('뒤 LiDAR 는 높이 차만큼, 모듈 슬롯은 함 가운데로 — 꺼진 슬롯은 그대로', () => {
    const rows = [row('LIDAR_LIVOX2', true, 0.17), row('SWITCH_HUB', true, 0.0), row('LIDAR_OUSTER', false, 0.132), row('LTE_5G', true, 0.085)];
    const prev = stackOf([row('LTE_5G', true)], { version: 'v12' });
    const next = stackOf(rows, { version: 'v12' });
    const out = restack(rows, prev, next);
    expect(out[0].z).toBeCloseTo(0.17 + COMM_H, 4);
    expect(out[1].z).toBeCloseTo(0.069 + COMM_H * 2.5, 4);
    expect(out[2].z).toBe(0.132);
    expect(out[3].z).toBeCloseTo(0.069 + COMM_H * 1.5, 4);
  });
  it('defaultCom 은 쌓기를 반영한 기본 자리', () => {
    const b = stackOf([row('SWITCH_HUB', true)], { version: 'v12' });
    expect(defaultCom(row('LIDAR_LIVOX2', true, 0, 0.17), b)[2]).toBeCloseTo(0.17 + COMM_H, 9);
  });
});

describe('HAL 문자열 — rcl Operation 과 같은 꼴(R = Rz·Ry·Rx, 도)', () => {
  it('config.ini 기본값을 읽고 되쓴다', () => {
    const m = parseHalTf('0.372824, 0.0, 0.127636, 0.0, 35.0, 0.0')!;
    expect(m[0][2]).toBeCloseTo(Math.sin(35 * Math.PI / 180), 6);
    expect(toHalTf(m)).toBe('0.372824,0.000000,0.127636,0.000000,35.000000,0.000000');
  });
  it('매뉴얼 행렬을 HAL 문자열로 — Mid-360S 앞은 rx −35, rz −90', () => {
    expect(toHalTf(LIDAR_TF.mid360s.front)).toBe('0.372940,0.000000,0.137690,-35.000000,0.000000,-90.000000');
    expect(sameTf(parseHalTf(toHalTf(LIDAR_TF.mid360s.rear)), LIDAR_TF.mid360s.rear)).toBe(true);
  });
  it('틀린 값은 null', () => {
    expect(parseHalTf('1,2,3')).toBeNull();
    expect(parseHalTf('1,2,3,4,5,')).toBeNull();
    expect(parseHalTf(undefined)).toBeNull();
  });
  it('기종 짐작', () => {
    expect(guessLivoxModel('0.372824,0,0.127636,0,35,0')).toBe('mid360');
    expect(guessLivoxModel(toHalTf(LIDAR_TF.mid360s.front))).toBe('mid360s');
  });
});

describe('IMU 는 하우징과 같이 옮긴다', () => {
  it('S 의 하우징 회전 = Mid-360 회전(자리는 기종마다 다르다)', () => {
    const rot = (m: number[][]) => m.slice(0, 3).map((r) => r.slice(0, 3).map((v) => Math.round(v * 1e4) / 1e4 + 0));
    expect(rot(housingOf(LIDAR_TF.mid360s.front, 'mid360s', true))).toEqual(rot(LIDAR_TF.mid360.front));
    expect(rot(housingOf(LIDAR_TF.mid360s.rear, 'mid360s', false))).toEqual(rot(LIDAR_TF.mid360.rear));
  });
  it('높이만 바뀌면 IMU 도 같은 높이만큼', () => {
    const oldTf = toHalTf(LIDAR_TF.mid360.rear);
    const next = lidarTf('mid360', false, PC_H);
    const imu = parseHalTf(movedImu(oldTf, '-0.2917,-0.0233,0.205176,0,-35,0', next, 'mid360', false)!)!;
    expect(imu[2][3]).toBeCloseTo(0.205176 + PC_H, 6);
    expect(imu[0][3]).toBeCloseTo(-0.2917, 6);
  });
  it('지금 값이 0 이면 손대지 않는다', () => {
    expect(movedImu('0,0,0,0,0,0', '1,0,0,0,0,0', LIDAR_TF.mid360.front, 'mid360', true)).toBeNull();
  });
});

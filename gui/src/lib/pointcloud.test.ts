import { describe, expect, it, vi } from 'vitest';

const rn = vi.hoisted(() => ({ Platform: { OS: 'android' as string } }));
vi.mock('react-native', () => rn);
import {
  addLidarViewer,
  attachPointcloudChannel,
  decodePointCloudZ,
  handlePointcloudFrame,
  POINTCLOUD_CODEC_HELLO,
  POINTCLOUD_CODEC_HELLO_NO_LIDAR,
  usePointCloud,
} from './pointcloud';
import { hmChannelOfSensorId, useHeightmapCloud } from './heightmapCloud';

const SORTED =
  'UFqBAAcAAAAAAAAAAACAvwAAAAAAAMA/AACAPwAAAAAAAAAAAAAQwAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AQAAAADAAAAAv5qZmb7AA/A5AAAAAAAAgD////AAAiIv//8AAAiIHSqpCH///wAABtRQAAG0FacG4GyKvwees/M1o9Q7/79hKnvwAAADcCv3wA==';
const SORTED_POS = [
  9.15508717e-5, -9.1560185e-5, -0.300000012, 1.24986267, -0.5, 0.10010986, 1.24986267, -0.45010072, 0.119794898, 1.30021977,
  -0.5, 0.10010986, 5.5, 1.00018311, 0.399963349, -2, 3.69978023, 0.0199963246, -2, 3.75013733, -0.000146506354,
];
const SORTED_ATTR = [7, 12, 0, 40, 64, 128, 255];
const KEPT =
  'UFqBAAcAAAAAAAAAAACAvwAAAAAAAMA/AACAPwAAAAAAAAAAAAAQwAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AQEAAADAAAAAv5qZmb7AA/A5AAAAAAAAgD////AAA3dh///gAADan4A3AAHRXdf//8AAEiINr//xgNsDaCsT4RF3/+jt313XG0jZwBu7iIlvyOQ=';
const KEPT_POS = [
  1.24986267, -0.5, 0.10010986, 1.30021977, -0.5, 0.10010986, -2, 3.75013733, -0.000146506354, 1.24986267, -0.45010072,
  0.119794898, 9.15508717e-5, -9.1560185e-5, -0.300000012, -2, 3.69978023, 0.0199963246, 5.5, 1.00018311, 0.399963349,
];
const KEPT_ATTR = [12, 40, 255, 0, 7, 128, 64];
const TF = [0, -1, 0, 1.5, 1, 0, 0, -2.25, 0, 0, 1, 0, 0, 0, 0, 1];

function bytes(b64: string): ArrayBuffer {
  const b = Buffer.from(b64, 'base64');
  return b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength) as ArrayBuffer;
}
const f32 = (a: number[]) => a.map((v) => Math.fround(v));

describe('decodePointCloudZ (PZ1)', () => {
  it('C++ 해독기와 같은 값을 낸다 — 정렬 장·순서 지킴 장', () => {
    for (const [b64, pos, attr] of [[SORTED, SORTED_POS, SORTED_ATTR], [KEPT, KEPT_POS, KEPT_ATTR]] as const) {
      const z = decodePointCloudZ(bytes(b64));
      expect(z).not.toBeNull();
      if (!z) return;
      expect(z.sensorId).toBe(0x81);
      expect(Array.from(z.tf)).toEqual(TF);
      expect(z.cloud.count).toBe(7);
      expect(Array.from(z.cloud.positions)).toEqual(f32([...pos]));
      expect(Array.from(z.cloud.reflectivity!)).toEqual(f32([...attr]));
    }
  });

  it('잘렸거나 머리가 틀린 것은 null', () => {
    for (const b64 of [SORTED, KEPT]) {
      const full = new Uint8Array(bytes(b64));
      for (let n = 0; n < full.length; n++) expect(decodePointCloudZ(full.slice(0, n).buffer)).toBeNull();
      const wrong = full.slice();
      wrong[0] = 0x58;
      expect(decodePointCloudZ(wrong.buffer)).toBeNull();
      const ver = full.slice();
      ver[72] = 2;
      expect(decodePointCloudZ(ver.buffer)).toBeNull();
      const huge = full.slice();
      new DataView(huge.buffer).setUint32(4, 1 << 24, true);
      expect(decodePointCloudZ(huge.buffer)).toBeNull();
    }
  });

  it('handlePointcloudFrame: PZ 높이 점군은 높이 스토어(몸 프레임)로, 라이다는 점군 스토어로', () => {
    useHeightmapCloud.getState().reset();
    expect(handlePointcloudFrame(bytes(SORTED))).toBe(true);
    const hm = useHeightmapCloud.getState().clouds[hmChannelOfSensorId(0x81)!];
    expect(hm?.count).toBe(7);

    const lidar = new Uint8Array(bytes(SORTED));
    new DataView(lidar.buffer).setUint16(2, 11, true);
    usePointCloud.getState().reset();
    expect(handlePointcloudFrame(lidar.buffer)).toBe(true);
    expect(usePointCloud.getState().clouds[11]).toBeUndefined();
    expect(usePointCloud.getState().lastAt).toBeDefined();
    const release = addLidarViewer();
    try {
      expect(handlePointcloudFrame(lidar.buffer)).toBe(true);
      const c = usePointCloud.getState().clouds[11];
      expect(c && Array.from(c.positions)).toEqual(f32([...SORTED_POS]));
    } finally {
      release();
    }
  });

  it('라이다는 해독 시간의 10배 동안 다음 장을 건너뛴다(느린 기기에서 JS 시간 상한)', () => {
    const lidar = new Uint8Array(bytes(SORTED));
    new DataView(lidar.buffer).setUint16(2, 12, true);
    const now = vi.spyOn(Date, 'now');
    const release = addLidarViewer();
    try {
      usePointCloud.getState().reset();
      now.mockReturnValueOnce(1000).mockReturnValueOnce(1013).mockReturnValue(1013);
      handlePointcloudFrame(lidar.buffer);
      const first = usePointCloud.getState().clouds[12];
      expect(first).toBeDefined();
      now.mockReturnValue(1100);
      handlePointcloudFrame(lidar.buffer);
      expect(usePointCloud.getState().clouds[12]).toBe(first);
      now.mockReturnValue(1131);
      handlePointcloudFrame(lidar.buffer);
      expect(usePointCloud.getState().clouds[12]).not.toBe(first);
    } finally {
      now.mockRestore();
      release();
    }
  });

  it('Draco 가 없는 플랫폼(시험 = native 스텁)에서 점이 든 옛 RP 는 false, 비움 RP 는 true', () => {
    const rp = new Uint8Array(72 + 10);
    const dv = new DataView(rp.buffer);
    dv.setUint16(0, 0x5052, true);
    dv.setUint16(2, 11, true);
    dv.setUint32(4, 5, true);
    expect(handlePointcloudFrame(rp.buffer)).toBe(false);
    const empty = rp.slice(0, 72);
    new DataView(empty.buffer).setUint32(4, 0, true);
    expect(handlePointcloudFrame(empty.buffer)).toBe(true);
  });

  it('채널을 열면 인사말을 보내고, 열린 직후의 RP 는 참다가 3초 뒤에도 RP 가 오면(옛 로봇) 닫는다', () => {
    const sent: string[] = [];
    let closed = false;
    const dc: any = { send: (s: string) => sent.push(s), close: () => { closed = true; } };
    const now = vi.spyOn(Date, 'now').mockReturnValue(5000);
    try {
      attachPointcloudChannel({ createDataChannel: () => dc });
      dc.onopen();
      expect(sent).toEqual([POINTCLOUD_CODEC_HELLO_NO_LIDAR, 'stair-edge1']);
      const rp = new Uint8Array(72 + 10);
      new DataView(rp.buffer).setUint16(0, 0x5052, true);
      new DataView(rp.buffer).setUint16(2, 11, true);
      new DataView(rp.buffer).setUint32(4, 5, true);
      now.mockReturnValue(5100);
      dc.onmessage({ data: rp.buffer });
      expect(closed).toBe(false);
      dc.onmessage({ data: bytes(SORTED) });
      expect(closed).toBe(false);
      now.mockReturnValue(8200);
      dc.onmessage({ data: rp.buffer });
      expect(closed).toBe(true);
    } finally {
      now.mockRestore();
      dc.onclose?.();
    }
  });

  it('native 는 LiDAR 를 그리려 할 때만 pz1, 아니면 pz1h — 바뀔 때마다 다시 보내고, 끊으면 라이다 장을 버린다. 웹은 늘 pz1', () => {
    const sent: string[] = [];
    const dc: any = { send: (s: string) => sent.push(s), close: () => {} };
    attachPointcloudChannel({ createDataChannel: () => dc });
    dc.onopen();
    expect(sent).toEqual(['pz1h', 'stair-edge1']);
    const a = addLidarViewer();
    const b = addLidarViewer();
    expect(sent).toEqual(['pz1h', 'stair-edge1', 'pz1']);
    usePointCloud.getState().apply(11, { positions: new Float32Array(3), reflectivity: null, count: 1, at: 1 });
    a();
    expect(sent).toEqual(['pz1h', 'stair-edge1', 'pz1']);
    b();
    expect(sent).toEqual(['pz1h', 'stair-edge1', 'pz1', 'pz1h']);
    expect(usePointCloud.getState().clouds[11]).toBeUndefined();
    dc.onclose();
    addLidarViewer()();
    expect(sent).toEqual(['pz1h', 'stair-edge1', 'pz1', 'pz1h']);

    rn.Platform.OS = 'web';
    try {
      const wsent: string[] = [];
      const wdc: any = { send: (s: string) => wsent.push(s), close: () => {} };
      attachPointcloudChannel({ createDataChannel: () => wdc });
      wdc.onopen();
      addLidarViewer()();
      expect(wsent).toEqual([POINTCLOUD_CODEC_HELLO, 'stair-edge1']);
      wdc.onclose();
    } finally {
      rn.Platform.OS = 'android';
    }
  });
});

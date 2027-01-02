import { decodeStairColumns, STAIR_MAP_ONLY_MAGIC } from './stairColumns';
import { decodePointCloudZ } from './pointcloudCodec';
import { decodeDracoPointCloud } from './dracoDecode';
import { toBodyFrame, type HmFrame } from './heightmapCloud';

export const STAIR_SAMPLE_MAGIC = 0x3253;
export const STAIR_TIMED_MAGIC = 0x3353;
export const STAIR_LEGS_MAGIC = 0x3453;
export const STAIR_POLICY_MAGIC = 0x3553;
type LegBatch = {
  ids: number[]; body: Float32Array; q: Float32Array; a: Float32Array; status: Float32Array;
};
export type StairSample = { stair: HmFrame; query: HmFrame; answer: HmFrame; legs?: LegBatch };

export async function decodeStairSample(data: ArrayBuffer, at: number): Promise<StairSample | null> {
  if (data.byteLength < 4) return null;
  const view = new DataView(data);
  const magic = view.getUint16(0, true);
  if (view.getUint16(2, true) !== 0x82) return null;
  const empty = { positions: new Float32Array(0), w: null, count: 0, at };
  if (magic === STAIR_MAP_ONLY_MAGIC) {
    const stair = decodeStairColumns(data, at);
    return stair && { stair, query: empty, answer: empty };
  }
  const namedLegs = magic === STAIR_LEGS_MAGIC;
  const policy = magic === STAIR_POLICY_MAGIC;
  const timed = magic === STAIR_TIMED_MAGIC || namedLegs || policy;
  if ((!timed && magic !== STAIR_SAMPLE_MAGIC) || data.byteLength < 12) return null;
  const mapBytes = view.getUint16(4, true);
  const count = view.getUint16(6, true);
  const qBytes = view.getUint32(8, true);
  if (policy && (count <= 4 || qBytes !== 0)) return null;
  const bodyOffset = 12 + mapBytes;
  if (namedLegs && (count < 1 || count > 4)) return null;
  if (count > 77 || mapBytes > 2048 || bodyOffset > data.byteLength) return null;
  const stair = mapBytes ? decodeStairColumns(data.slice(12, bodyOffset), at) : empty;
  if (!stair) return null;
  if (!count) return !qBytes && bodyOffset === data.byteLength ? { stair, query: empty, answer: empty } : null;
  const points = bodyOffset + (timed ? 56 : 64);
  if (points > data.byteLength) return null;
  const poseTime = timed ? view.getFloat64(bodyOffset + 48, true) : undefined;
  if (timed && !Number.isFinite(poseTime)) return null;
  const tf = new Float32Array(16);
  tf.set(new Float32Array(data.slice(bodyOffset, bodyOffset + 48)));
  tf[15] = 1;
  if (!tf.every(Number.isFinite)) return null;
  const frame = (xyz: Float32Array, w: Float32Array | null) =>
    ({ positions: toBodyFrame(tf, xyz, 3, count), w, count, at, poseTime });

  if (count <= 4) {
    if ((!namedLegs && qBytes) || data.byteLength !== points + 28 * count) return null;
    const values = new Float32Array(data.slice(points));
    if (!values.every(Number.isFinite)) return null;
    const q = new Float32Array(count * 3), a = new Float32Array(count * 3), status = new Float32Array(count);
    for (let i = 0; i < count; ++i) {
      q.set(values.subarray(i*7, i*7+3), i*3);
      status[i] = values[i*7+3];
      a.set(values.subarray(i*7+4, i*7+7), i*3);
    }
    if (namedLegs) {
      const ids = Array.from({ length: count }, (_, i) => ((qBytes >>> (4*i)) & 15) - 1);
      if (qBytes >>> (4*count) || ids.some(id => id < 0 || id > 3) || new Set(ids).size !== count) return null;
      return { stair: { ...stair, poseTime }, query: { ...empty, poseTime }, answer: { ...empty, poseTime },
        legs: { ids, body: tf, q, a, status } };
    }
    return { stair, query: frame(q, status), answer: frame(a, status) };
  }
  if (policy) {
    const z = decodePointCloudZ(data.slice(points), count * 2);
    if (!z || z.sensorId !== 0x82 || z.cloud.count !== count * 2 || !z.cloud.reflectivity) return null;
    const q = new Float32Array(count * 3), a = new Float32Array(count * 3), status = new Float32Array(count);
    for (let i = 0; i < count; ++i) {
      q.set(z.cloud.positions.subarray(i*6, i*6+3), i*3);
      a.set(z.cloud.positions.subarray(i*6+3, i*6+6), i*3);
      status[i] = Math.round(z.cloud.reflectivity[2*i]);
    }
    return { stair, query: frame(q, status), answer: frame(a, status) };
  }
  if (!qBytes || points + qBytes >= data.byteLength) return null;
  const [q, a] = await Promise.all([
    decodeDracoPointCloud(new Uint8Array(data, points, qBytes)),
    decodeDracoPointCloud(new Uint8Array(data, points + qBytes)),
  ]);
  if (q?.count !== count || a?.count !== count) return null;
  return { stair, query: frame(q.positions, q.reflectivity), answer: frame(a.positions, a.reflectivity) };
}

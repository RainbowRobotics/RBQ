import { decodePointCloudZ, POINTCLOUD_Z_MAGIC } from './pointcloudCodec';
import { useEffect } from 'react';
import { Platform } from 'react-native';
import { create } from 'zustand';
import { DRACO_SUPPORT, decodeDracoPointCloud, type DecodedCloud } from './dracoDecode';
import { HmChannel, hmChannelOfSensorId, toBodyFrame, useHeightmapCloud } from './heightmapCloud';
import { useElevationMap } from './elevationMap';
import { decodeStairColumns, STAIR_COLUMNS_MAGIC, STAIR_MAP_ONLY_MAGIC } from './stairColumns';
import { stairPoseHistory } from './stairPose';
import { decodeStairSample, STAIR_SAMPLE_MAGIC, STAIR_TIMED_MAGIC, STAIR_LEGS_MAGIC, STAIR_POLICY_MAGIC, type StairSample } from './stairSample';
import { useWallMap } from './wallMap';

export const POINTCLOUD_MAGIC = 0x5052;
const HEADER_BYTES = 2 + 2 + 4 + 64;
export { decodePointCloudZ, POINTCLOUD_Z_MAGIC } from './pointcloudCodec';
export const POINTCLOUD_CODEC_HELLO = 'pz1';
export const POINTCLOUD_CODEC_HELLO_NO_LIDAR = 'pz1h';
const LIDAR_SENSOR_IDS = [11, 12] as const;

export type CloudFrame = DecodedCloud & { at: number };

type PointCloudStore = {
  clouds: Partial<Record<number, CloudFrame>>;
  lastAt?: number;
  apply: (sensorId: number, frame: CloudFrame) => void;
  seen: (at: number) => void;
  reset: () => void;
};

export const usePointCloud = create<PointCloudStore>((set) => ({
  clouds: {},
  apply: (sensorId, frame) =>
    set((s) => ({ clouds: { ...s.clouds, [sensorId]: frame }, lastAt: frame.at })),
  seen: (at) => set({ lastAt: at }),
  reset: () => set({ clouds: {}, lastAt: undefined }),
}));

let stairGeneration = 0;
let appliedStairGeneration = 0;
let lastStairPoseTime = 0;
let feetPoseEpoch = stairPoseHistory.epoch;
type FootPoint = { xyz: Float32Array; status: number };
const queries = new Map<number, FootPoint>();
const answers = new Map<number, FootPoint>();
let legEpoch = 0;
let legacyEdgeGeneration = 0;
function clearLegs() {
  queries.clear();
  answers.clear();
}

function mergeLegs(sample: StairSample, legs: NonNullable<StairSample['legs']>) {
  legs.ids.forEach((id, i) => {
    const status = legs.status[i];
    queries.set(id, { xyz: legs.q.slice(3*i, 3*i+3), status });
    if (status > 0) answers.set(id, { xyz: legs.a.slice(3*i, 3*i+3), status });
  });
  function frame(points: Map<number, FootPoint>) {
    const world = new Float32Array(3*points.size), w = new Float32Array(points.size);
    let i = 0;
    for (let id = 0; id < 4; ++id) {
      const point = points.get(id);
      if (!point) continue;
      world.set(point.xyz, 3*i);
      w[i++] = point.status;
    }
    return { ...sample.query, positions: toBodyFrame(legs.body, world, 3, points.size),
      w, count: points.size, legHistory: true };
  }
  return { query: frame(queries), answer: frame(answers) };
}

export function resetAllClouds(): void {
  ++legEpoch;
  ++legacyEdgeGeneration;
  lastStairPoseTime = 0;
  clearLegs();
  usePointCloud.getState().reset();
  useHeightmapCloud.getState().reset();
  useWallMap.getState().reset();
  useElevationMap.getState().reset();
}

const LIDAR_DECODE_GAP = 10;
const lidarSkipUntil: Partial<Record<number, number>> = {};

let lidarViewers = 0;
const openDcs = new Set<{ dc: any; sent?: string }>();
function wantedHello(): string {
  return Platform.OS === 'web' || lidarViewers > 0 ? POINTCLOUD_CODEC_HELLO : POINTCLOUD_CODEC_HELLO_NO_LIDAR;
}
function sendHello(o: { dc: any; sent?: string }) {
  const h = wantedHello();
  if (o.sent === h) return;
  try { o.dc.send(h); o.sent = h; } catch {}
  if (h === POINTCLOUD_CODEC_HELLO_NO_LIDAR) usePointCloud.setState({ clouds: {} });
}
export function addLidarViewer(): () => void {
  lidarViewers++;
  openDcs.forEach(sendHello);
  let done = false;
  return () => { if (!done) { done = true; lidarViewers--; openDcs.forEach(sendHello); } };
}
export function useLidarViewer(active: boolean): void {
  useEffect(() => (active ? addLidarViewer() : undefined), [active]);
}

const decodeBusy: Partial<Record<number, boolean>> = {};

export function handlePointcloudFrame(data: ArrayBuffer): boolean {
  if (data.byteLength < 4) return true;
  const dv = new DataView(data);
  const magic = dv.getUint16(0, true);
  const named = magic === STAIR_LEGS_MAGIC;
  if (named || magic === STAIR_POLICY_MAGIC || magic === STAIR_SAMPLE_MAGIC || magic === STAIR_TIMED_MAGIC || magic === STAIR_MAP_ONLY_MAGIC) {
    const generation = ++stairGeneration;
    const epoch = legEpoch;
    const poseEpoch = stairPoseHistory.epoch;
    const at = Date.now();
    void decodeStairSample(data, at).then((s) => {
      if (!s || epoch !== legEpoch || poseEpoch !== stairPoseHistory.epoch || generation < appliedStairGeneration) return;
      if (feetPoseEpoch !== poseEpoch) {
        clearLegs();
        lastStairPoseTime = 0;
        feetPoseEpoch = poseEpoch;
      }
      const stamp = s.query.poseTime;
      if (stamp !== undefined && (stamp < lastStairPoseTime || !stairPoseHistory.acceptsSampleTime(stamp))) return;
      if (stamp !== undefined) lastStairPoseTime = stamp;
      appliedStairGeneration = generation;
      if (s.legs) {
        const feet = mergeLegs(s, s.legs);
        s = { ...s, ...feet };
      } else if (magic === STAIR_MAP_ONLY_MAGIC && queries.size) {
        const clouds = useHeightmapCloud.getState().clouds;
        s.query = clouds[HmChannel.FootQuery] ?? s.query;
        s.answer = clouds[HmChannel.FootAnswer] ?? s.answer;
      } else if (queries.size) {
        clearLegs();
      }
      const { stair, query, answer } = s;
      useHeightmapCloud.setState((state) => {
        const clouds = { ...state.clouds, [HmChannel.Stair]: stair,
          [HmChannel.FootQuery]: query, [HmChannel.FootAnswer]: answer };
        if (stair.stairEdges || !stair.count) {
          ++legacyEdgeGeneration;
          delete clouds[HmChannel.StairEdge];
        }
        return { clouds, lastAt: at };
      });
    }).catch(() => {});
    return true;
  }
  if (magic === STAIR_COLUMNS_MAGIC) {
    const frame = decodeStairColumns(data, Date.now());
    if (frame) useHeightmapCloud.getState().apply(HmChannel.Stair, frame);
    return true;
  }
  if (data.byteLength < HEADER_BYTES) return true;
  if (magic === POINTCLOUD_Z_MAGIC) {
    const id = dv.getUint16(2, true);
    const isLidar = (LIDAR_SENSOR_IDS as readonly number[]).includes(id);
    const t0 = Date.now();
    if (isLidar && lidarViewers === 0) { usePointCloud.getState().seen(t0); return true; }
    if (isLidar && t0 < (lidarSkipUntil[id] ?? 0)) return true;
    const z = decodePointCloudZ(data);
    if (isLidar) lidarSkipUntil[id] = t0 + (Date.now() - t0) * LIDAR_DECODE_GAP;
    if (!z) return true;
    const hz = hmChannelOfSensorId(z.sensorId);
    const at = Date.now();
    if (hz !== null) useHeightmapCloud.getState().apply(hz, { positions: toBodyFrame(z.tf, z.cloud.positions, 3, z.cloud.count), w: z.cloud.reflectivity, count: z.cloud.count, at });
    else if ((LIDAR_SENSOR_IDS as readonly number[]).includes(z.sensorId)) usePointCloud.getState().apply(z.sensorId, { ...z.cloud, at });
    return true;
  }
  if (magic !== POINTCLOUD_MAGIC) return true;
  const sensorId = dv.getUint16(2, true);
  const hm = hmChannelOfSensorId(sensorId);
  if (hm === null && !(LIDAR_SENSOR_IDS as readonly number[]).includes(sensorId)) return true;
  if (dv.getUint32(4, true) === 0) {
    if (hm === HmChannel.StairEdge) ++legacyEdgeGeneration;
    if (hm !== null) useHeightmapCloud.getState().apply(hm, { positions: new Float32Array(0), w: null, count: 0, at: Date.now() });
    else usePointCloud.getState().apply(sensorId, { positions: new Float32Array(0), reflectivity: null, count: 0, at: Date.now() });
    return true;
  }
  if (data.byteLength <= HEADER_BYTES) return true;
  if (!DRACO_SUPPORT.available) return false;
  if (decodeBusy[sensorId]) return true;
  decodeBusy[sensorId] = true;
  const tf = hm !== null ? new Float32Array(data.slice(8, HEADER_BYTES)) : null;
  const bytes = new Uint8Array(data, HEADER_BYTES);
  const edgeGeneration = legacyEdgeGeneration;
  decodeDracoPointCloud(bytes)
    .then((d) => {
      if (!d || (hm === HmChannel.StairEdge && edgeGeneration !== legacyEdgeGeneration)) return;
      const at = Date.now();
      if (hm !== null) {
        useHeightmapCloud.getState().apply(hm, { positions: toBodyFrame(tf!, d.positions, 3, d.count), w: d.reflectivity, count: d.count, at });
      } else {
        usePointCloud.getState().apply(sensorId, { ...d, at });
      }
    })
    .catch(() => {})
    .finally(() => { decodeBusy[sensorId] = false; });
  return true;
}

const OLD_ROBOT_GRACE_MS = 3000;

export function attachPointcloudChannel(pc: any) {
  try {
    const dc = pc.createDataChannel('pointcloud');
    dc.binaryType = 'arraybuffer';
    let openedAt = Date.now();
    const o: { dc: any; sent?: string } = { dc };
    dc.onopen = () => {
      openedAt = Date.now();
      openDcs.add(o);
      sendHello(o);
      try { dc.send('stair-edge1'); } catch { }
    };
    dc.onclose = () => { openDcs.delete(o); };
    dc.onmessage = (e: any) => {
      const d = e?.data;
      if (d instanceof ArrayBuffer && !handlePointcloudFrame(d) && Date.now() - openedAt > OLD_ROBOT_GRACE_MS) {
        try { dc.close(); } catch {}
      }
    };
  } catch {}
}

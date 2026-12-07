import { expect, it, vi } from 'vitest';
vi.mock('react-native', () => ({ Platform: { OS: 'android' } }));
import { decodeStairSample, STAIR_SAMPLE_MAGIC } from './stairSample';
import { handlePointcloudFrame, resetAllClouds } from './pointcloud';
import { stairPoseHistory } from './stairPose';
import type { RobotState } from './robotState';
import { HmChannel, useHeightmapCloud } from './heightmapCloud';

const map = Uint8Array.from('533182000000000000000000f304353ff304353f0000404000000040000080bf000000bf0500010200313f0000803f'.match(/../g)!, h => parseInt(h,16));
function sample() {
  const data = new ArrayBuffer(12 + map.length + 64 + 28), view = new DataView(data);
  view.setUint16(0, STAIR_SAMPLE_MAGIC, true); view.setUint16(2, 0x82, true);
  view.setUint16(4,map.length,true); view.setUint16(6,1,true);
  new Uint8Array(data,12,map.length).set(map);
  const values=[1,0,0,2, 0,1,0,1, 0,0,1,0, 0,0,0,1, 3,2,1,2, 3.2,2,1];
  values.forEach((v,i)=>view.setFloat32(12+map.length+4*i,v,true));
  return data;
}
it('publishes the map and both points together in the frozen body frame', async () => {
  const s = (await decodeStairSample(sample(),123))!;
  expect(s.stair.count).toBe(302*2); expect([...s.query.positions]).toEqual([1,1,1]);
  expect(s.answer.positions[0]).toBeCloseTo(1.2); expect(s.answer.w![0]).toBe(2);
  const changes: number[]=[];
  const off=useHeightmapCloud.subscribe((state)=>changes.push(Object.keys(state.clouds).length));
  try {
    handlePointcloudFrame(sample()); await Promise.resolve(); await Promise.resolve();
    expect(changes).toEqual([3]);
    handlePointcloudFrame(sample()); resetAllClouds(); await Promise.resolve();
    expect(useHeightmapCloud.getState().clouds[HmChannel.Stair]).toBeUndefined();
  } finally { off(); resetAllClouds(); }
});
it('rejects a partial sample and clears all three layers on an empty one', async () => {
  expect(await decodeStairSample(sample().slice(0,-1),0)).toBeNull();
  const empty=new ArrayBuffer(12), h=new DataView(empty);
  h.setUint16(0,STAIR_SAMPLE_MAGIC,true); h.setUint16(2,0x82,true);
  const s=await decodeStairSample(empty,1);
  expect([s?.stair.count,s?.query.count,s?.answer.count]).toEqual([0,0,0]);
});

it('drops the standalone Edge received before negotiation when the first mask arrives', async () => {
  const store = useHeightmapCloud;
  store.getState().apply(HmChannel.StairEdge, { positions: new Float32Array(6), w: null, count: 2, at: 1 });
  try {
    handlePointcloudFrame(sample());
    await Promise.resolve(); await Promise.resolve();
    expect(store.getState().clouds[HmChannel.StairEdge]?.count).toBe(2);
    const modern = new Uint8Array(map.length+1);
    modern.set(map);
    new DataView(modern.buffer).setUint16(0,0x4d53,true);
    modern[36] |= 0x40;
    modern[map.length] = 255;
    handlePointcloudFrame(modern.buffer);
    await Promise.resolve(); await Promise.resolve();
    expect(store.getState().clouds[HmChannel.Stair]?.stairEdges?.count).toBe(0);
    expect(store.getState().clouds[HmChannel.StairEdge]).toBeUndefined();
  } finally { resetAllClouds(); }
});

it('reads Motion pose time in place of the constant affine row, preserving all points', async () => {
  const old = new Uint8Array(sample());
  const head = 12 + map.length;
  const timed = new Uint8Array(old.length-8);
  timed.set(old.subarray(0,head+48));
  timed.set(old.subarray(head+64),head+56);
  const h = new DataView(timed.buffer);
  h.setUint16(0,0x3353,true);
  const stamp = 1795762245.125;
  h.setFloat64(head+48,stamp,true);
  const s = (await decodeStairSample(timed.buffer,stamp*1000+250))!;
  expect(s.query.poseTime).toBe(stamp);
  expect(s.answer.poseTime).toBe(stamp);
  expect([...s.query.positions]).toEqual([1,1,1]);
  expect(s.answer.positions[0]).toBeCloseTo(1.2);
});

function legBatch(ids: number[], stamp: number, bodyX: number, ok = true) {
  const data = new ArrayBuffer(12 + 56 + 28*ids.length);
  const v = new DataView(data);
  v.setUint16(0, 0x3453, true);
  v.setUint16(2, 0x82, true);
  v.setUint16(6, ids.length, true);
  v.setUint32(8, ids.reduce((tags, id, i) => tags | (id+1) << (4*i), 0), true);
  [1,0,0,bodyX, 0,1,0,0, 0,0,1,0].forEach((x,i) => v.setFloat32(12+4*i,x,true));
  v.setFloat64(60,stamp,true);
  ids.forEach((id,i) => {
    const x = 10+id+(ok ? 0 : 2);
    [x,0,0,ok ? 1 : 0,x+.25,0,0].forEach((f,k) => v.setFloat32(68+28*i+4*k,f,true));
  });
  return data;
}

it('keeps four real leg slots across steps, body motion and a failed search, then clears on disconnect', async () => {
  resetAllClouds();
  const get = (ch: HmChannel) => useHeightmapCloud.getState().clouds[ch]!;
  const xs = (ch: HmChannel) => [...get(ch).positions].filter((_,i) => i%3 === 0);
  try {
    handlePointcloudFrame(legBatch([0,3], 10, 0));
    handlePointcloudFrame(legBatch([1,2], 11, 1));
    await Promise.resolve();
    expect(xs(HmChannel.FootQuery)).toEqual([9,10,11,12]);
    expect(xs(HmChannel.FootAnswer)).toEqual([9.25,10.25,11.25,12.25]);
    handlePointcloudFrame(legBatch([0,3], 12, 2,false));
    await Promise.resolve();
    expect(xs(HmChannel.FootQuery)).toEqual([10,9,10,13]);
    expect(xs(HmChannel.FootAnswer)).toEqual([8.25,9.25,10.25,11.25]);
    handlePointcloudFrame(legBatch([0,3], 11, 100));
    const mapOnly = map.slice();
    new DataView(mapOnly.buffer).setUint16(0,0x4d53,true);
    handlePointcloudFrame(mapOnly.buffer);
    await Promise.resolve();
    expect(xs(HmChannel.FootAnswer)).toEqual([8.25,9.25,10.25,11.25]);
    expect(get(HmChannel.Stair).poseTime).toBeUndefined();
    expect(get(HmChannel.FootQuery).poseTime).toBe(12);
    resetAllClouds();
    handlePointcloudFrame(legBatch([1,2], 1, 0,false));
    await Promise.resolve();
    expect(get(HmChannel.FootQuery).count).toBe(2);
    expect(get(HmChannel.FootAnswer).count).toBe(0);
    expect(await decodeStairSample(legBatch([1,1], 2, 0),0)).toBeNull();
  } finally { resetAllClouds(); }
});

it('recovers both foot layers when the Motion clock steps back on a live connection', async () => {
  resetAllClouds();
  stairPoseHistory.clear();
  const motion = (time: number) => stairPoseHistory.push({ time } as RobotState);
  const feet = () => useHeightmapCloud.getState().clouds[HmChannel.FootQuery];
  try {
    motion(1000);
    handlePointcloudFrame(legBatch([0, 3], 1000, 0));
    await Promise.resolve();
    expect(feet()?.poseTime).toBe(1000);

    handlePointcloudFrame(legBatch([0, 3], 1000.1, 0));
    motion(100);
    handlePointcloudFrame(legBatch([1, 2], 100, 0));
    await Promise.resolve();
    expect(feet()?.poseTime).toBe(100);
    expect(feet()?.count).toBe(2);

    handlePointcloudFrame(legBatch([0, 3], 1000.2, 0));
    await Promise.resolve();
    expect(feet()?.poseTime).toBe(100);
    motion(100.1);
    handlePointcloudFrame(legBatch([0, 3], 100.1, 0));
    await Promise.resolve();
    expect(useHeightmapCloud.getState().clouds[HmChannel.FootAnswer]?.count).toBe(4);
  } finally { stairPoseHistory.clear(); resetAllClouds(); }
});

it('accepts the next valid foot sample after a corrupt packet with a future timestamp', async () => {
  resetAllClouds();
  try {
    handlePointcloudFrame(legBatch([0, 0], 999, 0));
    handlePointcloudFrame(legBatch([0, 3], 10, 0));
    await Promise.resolve();
    expect(useHeightmapCloud.getState().clouds[HmChannel.FootQuery]?.poseTime).toBe(10);
  } finally { resetAllClouds(); }
});

it('decodes a policy batch in query order on the native pointcloud channel', async () => {
  const packet = Uint8Array.from(Buffer.from('UzWCAAAABQAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AAAAAAAAAAAAAAAAAAAAAAAAgD8AAAAAAAAAAAAAKUBQWoIACgAAAAAAgD8AAAAAAAAAAAAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAAAAAIA/AAAAAAAAAAAAAAAAAAAAAAAAgD8BAQAAAAAAAAAAAAAAACACiDkAAAAAgYAAPAAP//8AAAeIA/oeD///AAAA/rh4v1w8YA8OGAPDhfrw8X68PD+eHh/A', 'base64')).buffer;
  expect(handlePointcloudFrame(packet)).toBe(true);
  await Promise.resolve();
  const { clouds } = useHeightmapCloud.getState();
  for (let i = 0; i < 5; ++i) {
    expect(clouds[HmChannel.FootQuery]?.positions[3*i]).toBeCloseTo(i, 3);
    expect(clouds[HmChannel.FootAnswer]?.positions[3*i]).toBeCloseTo(i + .25, 3);
    expect(clouds[HmChannel.FootAnswer]?.w?.[i]).toBe(i % 3);
  }
  expect(await decodeStairSample(packet.slice(0, -4), 0)).toBeNull();
  resetAllClouds();
});

import { describe, expect, it } from 'vitest';
import { archivedStairColumns, decodeStairColumns } from './stairColumns';

const pose = Float32Array.from([0,-1,0,3, 1,0,0,2, 0,0,1,-1, 0,0,0,1]);
const sample = '533182000000000000000000f304353ff304353f0000404000000040000080bf000000bf0500010200313f0000803f';
const wire = () => Uint8Array.from(sample.match(/../g)!, b => parseInt(b,16)).buffer;
describe('fixed-width controller Stair', () => {
  it('keeps the same map columns and full bar width under rotation and translation', () => {
    expect(decodeStairColumns(wire(),42)!.count).toBe(302*2);
    const packet = wire();
    new DataView(packet).setFloat32(20,2,true);
    const shifted = pose.slice();
    shifted[3] = 2;
    const f = decodeStairColumns(packet,42)!;
    expect(f.count).toBe(302*2);
    expect(f.positions[0]).toBeCloseTo(3.015,5);
    expect(f.positions[3]).toBeCloseTo(0.995,5);
    expect(f.positions[1]).toBeCloseTo(.49,5);
    expect(f.positions[2]).toBe(-.75);
    expect(f.positions[301*6+1]).toBeCloseTo(3.5,5);
    const recorded=archivedStairColumns(shifted,Float32Array.of(2,0,0,73,10,-.5,402,.25),42)!;
    for (let i=0;i<f.positions.length;++i) expect(f.positions[i]).toBeCloseTo(recorded.positions[i],5);
  });
  it('keeps the original height and index of every visible column in a dense archive', () => {
    const words=new Float32Array(408);
    words[3]=73;
    for(let u=0;u<402;++u) words[4+u]=Math.sin(u)/16;
    const tf = Float32Array.of(1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1);
    const frame=archivedStairColumns(tf,words,0)!;
    expect(frame.count).toBe(302*2);
    expect(frame.positions.length).toBe(302*6);
    for(let i=0;i<302;++i) {
      expect(frame.positions[i*6]).toBeCloseTo(-1.51+i*.01,6);
      expect(frame.positions[i*6+2]).toBe(words[4+50+i]);
    }
  });
  it('restores the central 302 transmitted columns at their original map coordinates', () => {
    const packet = new Uint8Array(39);
    const view = new DataView(packet.buffer);
    view.setUint16(0, 0x4d53, true);
    view.setUint16(2, 0x82, true);
    view.setFloat32(16, 1, true);
    view.setFloat32(32, .125, true);
    packet.set([0x82, 0, 38], 36);
    const frame = decodeStairColumns(packet.buffer, 0)!;
    const tf = Float32Array.of(1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1);
    const archive = archivedStairColumns(tf, Float32Array.of(1,0,0,73,402,.125), 0)!;
    expect(frame.positions).toEqual(archive.positions);
    packet[38] = 51;
    expect(decodeStairColumns(packet.buffer, 0)).toBeNull();
  });
  it('matches live and archived edge cells, including row limits, rotation and display trim', () => {
    const packet = new Uint8Array(79);
    const view = new DataView(packet.buffer);
    view.setUint16(0, 0x4d53, true);
    view.setUint16(2, 0x82, true);
    view.setFloat32(12, Math.SQRT1_2, true);
    view.setFloat32(16, Math.SQRT1_2, true);
    view.setFloat32(32, .125, true);
    packet.set([0xc2, 0, 38, 8, 194, 1], 36);
    packet[78] = 32;
    const words = new Float32Array(8 + 28);
    words.set([1,0,0,73,402,.125,0,0,8,194]);
    for (const u of [49,50,351,352]) words[10+(u>>4)] += 1 << (u%16);
    const rotated = Float32Array.of(0,-1,0,0, 1,0,0,0, 0,0,1,0, 0,0,0,1);
    const live = decodeStairColumns(packet.buffer, 0)!.stairEdges!;
    const archived = archivedStairColumns(rotated, words, 0)!.stairEdges!;
    expect(live.count).toBe(4);
    expect(Array.from(live.positions)).toEqual(Array.from(archived.positions));
    expect(live.positions[0]).toBeCloseTo(.935);
    expect(live.positions[3]).toBeCloseTo(-.925);
    expect(live.positions[2]).toBe(.125);
    expect(live.positions[1]).toBeCloseTo(-1.51);
    expect(live.positions[7]).toBeCloseTo(1.50);
    expect(decodeStairColumns(packet.slice(0,-1).buffer, 0)).toBeNull();
    packet[39] = 255;
    expect(decodeStairColumns(packet.slice(0,40).buffer, 1)!.stairEdges!.count).toBe(0);
  });
  it('rejects truncation, invalid mask length, unrelated sensor IDs and incomplete archives', () => {
    const p=wire();
    expect(decodeStairColumns(p.slice(0,-1),0)).toBeNull();
    new DataView(p).setUint8(36,52);
    expect(decodeStairColumns(p,0)).toBeNull();
    new DataView(p).setUint16(2,0x83,true);
    expect(decodeStairColumns(p,0)).toBeNull();
    expect(archivedStairColumns(pose,Float32Array.of(1,0,0,73,87,-.1),0)).toBeNull();
  });
});

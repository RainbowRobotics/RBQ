import { describe, it, expect } from 'vitest';
import { parseThermalView, stepRange, thermalPictureRect } from './thermalView';

const frame = (json: string) => {
  const body = new TextEncoder().encode(json);
  const buf = new Uint8Array(3 + 8 + body.length);
  buf.set([0x56, 0x53, 34], 0);
  buf.set(body, 11);
  return buf.buffer;
};

describe('parseThermalView', () => {
  it('Ptz 가 보내는 JSON 을 그대로', () => {
    const v = parseThermalView(frame(JSON.stringify({
      width: 384, height: 288, palette: 1, lo: 15.9, hi: 36.4, min: 15.9, max: 36.4,
      min_point: { x: 3, y: 4 }, max_point: { x: 200, y: 100 },
      regions: [{ id: 1, type: 'spot', x: 0.5, y: 0.5 }], rois: [{ id: 1, type: 'spot', pixels: 1, min: 22.1, avg: 22.1, max: 22.1 }],
    })), 3);
    expect(v?.width).toBe(384);
    expect(v?.max_point).toEqual({ x: 200, y: 100 });
    expect(v?.regions[0].type).toBe('spot');
    expect(v?.rois[0].avg).toBe(22.1);
  });
  it('`{}` 는 끊김(null)', () => {
    expect(parseThermalView(frame('{}'), 3)).toBeNull();
  });
  it('목록이 없어도 빈 목록', () => {
    const v = parseThermalView(frame('{"width":384,"height":288,"palette":0,"lo":1,"hi":2,"min":1,"max":2,"min_point":{"x":0,"y":0},"max_point":{"x":0,"y":0}}'), 3);
    expect(v?.regions).toEqual([]);
    expect(v?.rois).toEqual([]);
  });
});

describe('thermalPictureRect', () => {
  it('4:3 을 16:9 칸 가운데에 — 양옆 12.5 %', () => {
    expect(thermalPictureRect(1280, 720, 384, 288)).toEqual({ x: 160, y: 0, w: 960, h: 720 });
  });
  it('16:9(시뮬 384×216)는 꽉 채운다', () => {
    expect(thermalPictureRect(1280, 720, 384, 216)).toEqual({ x: 0, y: 0, w: 1280, h: 720 });
  });
  it('세로로 긴 칸이면 위아래가 빈다', () => {
    expect(thermalPictureRect(400, 400, 384, 288)).toEqual({ x: 0, y: 50, w: 400, h: 300 });
  });
});

describe('stepRange', () => {
  it('10 °C 씩', () => {
    expect(stepRange(20, 40, 'lo', -1)).toEqual([10, 40]);
    expect(stepRange(20, 40, 'hi', 1)).toEqual([20, 50]);
  });
  it('최고는 최저 + 10 아래로, 최저는 최고 − 10 위로 못 간다', () => {
    expect(stepRange(20, 30, 'hi', -1)).toBeNull();
    expect(stepRange(20, 30, 'lo', 1)).toBeNull();
    expect(stepRange(20, 40, 'lo', 1)).toEqual([30, 40]);
  });
  it('끝(−50 · 600)', () => {
    expect(stepRange(-50, 40, 'lo', -1)).toBeNull();
    expect(stepRange(20, 600, 'hi', 1)).toBeNull();
  });
});

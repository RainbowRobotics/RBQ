import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { drawnFace, FACE_STALE_MS, useFaceBoxes } from './faceBoxes';
import { handleVisionStateFrame } from './visionStateDc';

const send = (json: string) => {
  const body = new TextEncoder().encode(json);
  const buf = new Uint8Array(3 + 8 + body.length);
  buf.set([0x56, 0x53, 36], 0);
  buf.set(body, 11);
  handleVisionStateFrame(buf.buffer);
};
const FACE = { x: 0.1, y: 0.2, w: 0.12, h: 0.25, s: 0.87 };

describe('faceBoxes', () => {
  beforeEach(() => { vi.useFakeTimers(); useFaceBoxes.setState({ view: 0, faces: [] }); });
  afterEach(() => { vi.useRealTimers(); });

  it('로봇이 보낸 자리를 그대로', () => {
    send(JSON.stringify({ view: 2, t: 12.346, faces: [FACE] }));
    expect(useFaceBoxes.getState()).toEqual({ view: 2, faces: [FACE] });
  });
  it('`{}` 와 얼굴 없음은 지운다', () => {
    for (const none of ['{}', JSON.stringify({ view: 1, t: 1, faces: [] })]) {
      send(JSON.stringify({ view: 1, t: 1, faces: [FACE] }));
      send(none);
      expect(useFaceBoxes.getState().faces).toEqual([]);
    }
  });
  it('계속 오면 남고, 끊기면 1초 뒤 지운다', () => {
    for (let i = 0; i < 5; i++) { send(JSON.stringify({ view: 1, t: i, faces: [FACE] })); vi.advanceTimersByTime(FACE_STALE_MS - 100); }
    expect(useFaceBoxes.getState().faces).toHaveLength(1);
    vi.advanceTimersByTime(200);
    expect(useFaceBoxes.getState().faces).toEqual([]);
  });
  it('상자는 사방으로 15% 넓혀 그리고 화면 밖은 자른다', () => {
    const near = (a: object, b: number[]) => Object.values(a).forEach((v, i) => expect(v).toBeCloseTo(b[i]));
    near(drawnFace({ x: 0.4, y: 0.4, w: 0.2, h: 0.2, s: 1 }), [0.37, 0.37, 0.26, 0.26]);
    near(drawnFace({ x: 0, y: 0.8, w: 0.2, h: 0.2, s: 1 }), [0, 0.77, 0.23, 0.23]);
  });
  it('숫자가 아닌 자리는 버리고, 깨진 글은 무시한다', () => {
    send(JSON.stringify({ view: 1, t: 1, faces: [{ ...FACE, x: null }, FACE] }));
    expect(useFaceBoxes.getState().faces).toEqual([FACE]);
    send('{"view":1,');
    expect(useFaceBoxes.getState().faces).toEqual([FACE]);
  });
});

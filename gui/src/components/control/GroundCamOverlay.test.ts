import { expect, it, vi } from 'vitest';
import { findAll, mount } from '@/testing/miniReact';
import { useCameraCalib, type CamCalib, type CameraCalibSet } from '@/lib/cameraCalib';

vi.mock('react-native', () => ({ View: 'View', StyleSheet: { absoluteFill: {} } }));
vi.mock('@/lib/webrtcClient', () => ({ useWebrtcStream: () => ({ stream: null }), webrtcClient: { connect: () => {}, setSource: () => {} } }));
vi.mock('@/lib/cameraViews', () => ({ holdCameraView: () => {}, releaseCameraView: () => {} }));
vi.mock('@/lib/visionSources', () => ({ STAIRS_STREAM_ID: 13 }));
vi.mock('@/lib/wallMap', () => ({ useWallMap: (f: (s: unknown) => unknown) => f({ frame: { rows: 100, cols: 100, gs: 0.05 } }) }));
vi.mock('@/store/robot', () => ({ useRobot: (f: (s: unknown) => unknown) => f({ ip: 'robot' }) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: { getState: () => ({ robot: { groundPos: [0, 0, 0.45], groundRpy: [0, 0, 0] } }) } }));

import { GroundCamOverlay } from './GroundCamOverlay.web';

const OAK: CamCalib = {
  fx: 1082.054, fy: 1081.818, cx: 957.406, cy: 548.147, width: 1920, height: 1080,
  coeffs: [7.89129, 9.56631, 0.00128, -0.0004, -1.47197, 7.91657, 12.08799, -0.66976],
  tf: [0.01474, 0.00264, 0.99989, 0.39928, -0.99989, -0.00332, 0.01474, 0, 0.00336, -0.99999, 0.0026, 0.03445, 0, 0, 0, 1],
};
const OFF: CamCalib = { ...OAK, width: 0, height: 0 };
const W = 1280, H = 720;

function drawnAt(u: number, v: number) {
  const data = new Uint8ClampedArray(W * H * 4);
  for (let y = 0; y < H / 2; y++) for (let x = 0; x < W / 2; x++) if (Math.hypot(x - u / 3, y - v / 3) <= 8) data[(y * W + x) * 4] = 255;
  let frame = () => {};
  let out = new Uint8ClampedArray();
  vi.stubGlobal('document', { createElement: () => ({ getContext: () => ({ drawImage: () => {}, getImageData: () => ({ width: W, height: H, data }) }) }) });
  vi.stubGlobal('requestAnimationFrame', (f: () => void) => { frame = f; return 1; });
  vi.stubGlobal('cancelAnimationFrame', () => {});
  vi.spyOn(performance, 'now').mockReturnValue(1000);
  const m = mount(() => GroundCamOverlay({ size: 300 }));
  const ref = (type: string) => findAll(m.tree, (e) => e.type === type)[0].props.ref;
  ref('video')({ readyState: 4, videoWidth: W, videoHeight: H });
  ref('canvas')({ getContext: () => ({
    createImageData: (w: number, h: number) => ({ data: new Uint8ClampedArray(w * h * 4) }),
    putImageData: (d: { data: Uint8ClampedArray<ArrayBuffer> }) => { out = d.data; },
  }) });
  frame();
  m.unmount();
  const n = Math.sqrt(out.length / 4);
  let count = 0, x = 0, y = 0;
  for (let i = 0; i < n * n; i++) if (out[i * 4] === 255 && out[i * 4 + 3] > 0) { count++; x += 2.5 - (Math.floor(i / n) * 5) / n; y += 2.5 - ((i % n) * 5) / n; }
  return { count, x: x / count, y: y / count };
}

it.each([
  { x: 1.7, y: 0.5, u: 578.3, v: 930.4 },
  { x: 1.5, y: -0.4, u: 1340.7, v: 1000.5 },
  { x: 1.7, y: -0.7, u: 1507.8, v: 924.9 },
])('OAK 전방 카메라에 찍힌 바닥의 점(앞 $x m, 왼쪽 $y m)이 제자리에 펴진다', ({ x, y, u, v }) => {
  useCameraCalib.getState().apply({ front: OAK, rear: OFF, bottom0: OFF, bottom1: OFF, bottom2: OFF, bottom3: OFF } satisfies CameraCalibSet);
  const at = drawnAt(u, v);
  expect(at.count).toBeGreaterThan(0);
  expect(Math.abs(at.x - x)).toBeLessThan(0.05);
  expect(Math.abs(at.y - y)).toBeLessThan(0.05);
});

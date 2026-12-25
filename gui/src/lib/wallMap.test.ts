import { describe, expect, it } from 'vitest';
import { attachWallmapChannel, decodeWallMapZ, handleWallMapFrame, useWallMap, WALLMAP_CODEC_HELLO } from './wallMap';

const FIXTURE =
  'V1oBBgAAAAsAAADNzEw9AAAAAAAAgL8AAAAAAADAPwAAgD8AAAAAAAAAAAAAEMAAAAAAAAAAAAAAgD8AAAAAAAAAAAAAAAAAAAAAAACAP3+uZYygBxup/IA=';
const TF = [0, -1, 0, 1.5, 1, 0, 0, -2.25, 0, 0, 1, 0, 0, 0, 0, 1];

function bytes(b64: string): ArrayBuffer {
  const b = Buffer.from(b64, 'base64');
  return b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength) as ArrayBuffer;
}

function want(): Uint8Array {
  const c = new Uint8Array(66);
  for (let i = 0; i < 66; i++) c[i] = i % 13 < 3 ? 255 : 0;
  c[30] = 7;
  c.fill(255, 44);
  return c;
}

describe('decodeWallMapZ (WZ1)', () => {
  it('C++ 인코더가 만든 격자를 한 칸도 안 틀리고 푼다', () => {
    const g = decodeWallMapZ(bytes(FIXTURE));
    expect(g).not.toBeNull();
    if (!g) return;
    expect([g.rows, g.cols]).toEqual([6, 11]);
    expect(g.gs).toBeCloseTo(0.05, 6);
    expect(Array.from(g.tf)).toEqual(TF);
    expect(Array.from(g.cells)).toEqual(Array.from(want()));
  });

  it('잘렸거나 머리가 틀린 것은 null', () => {
    const full = new Uint8Array(bytes(FIXTURE));
    for (let n = 0; n < full.length; n++) expect(decodeWallMapZ(full.slice(0, n).buffer)).toBeNull();
    const wrong = full.slice();
    wrong[0] = 0x58;
    expect(decodeWallMapZ(wrong.buffer)).toBeNull();
    const ver = full.slice();
    ver[2] = 2;
    expect(decodeWallMapZ(ver.buffer)).toBeNull();
  });

  it('handleWallMapFrame 은 WZ 와 옛 WM 을 같은 격자로 넣는다', () => {
    useWallMap.getState().reset();
    handleWallMapFrame(bytes(FIXTURE));
    const z = useWallMap.getState().frame;
    expect(z && Array.from(z.cells)).toEqual(Array.from(want()));

    const wm = new Uint8Array(78 + 66);
    const dv = new DataView(wm.buffer);
    dv.setUint16(0, 0x574d, true);
    dv.setInt32(2, 6, true);
    dv.setInt32(6, 11, true);
    dv.setFloat32(10, 0.05, true);
    TF.forEach((v, i) => dv.setFloat32(14 + i * 4, v, true));
    wm.set(want(), 78);
    useWallMap.getState().reset();
    handleWallMapFrame(wm.buffer);
    const m = useWallMap.getState().frame;
    expect(m && Array.from(m.cells)).toEqual(Array.from(want()));
    expect(m && Array.from(m.tf)).toEqual(Array.from(z!.tf));
  });

  it('채널이 열리면 압축 인사말을 보낸다', () => {
    const sent: string[] = [];
    const dc: any = { send: (s: string) => sent.push(s) };
    attachWallmapChannel({ createDataChannel: () => dc });
    dc.onopen();
    expect(sent).toEqual([WALLMAP_CODEC_HELLO]);
  });
});

import { describe, expect, it, vi } from 'vitest';
import { DownloadStatusError, fetchResuming } from './fetchResuming';

const FILE = Uint8Array.from({ length: 1000 }, (_, i) => i % 251);

function robot({ cuts, range = true, etag = '"a"' }: { cuts: number[]; range?: boolean; etag?: string }) {
  const asked: (string | undefined)[] = [];
  const get = vi.fn(async (h: Record<string, string>) => {
    asked.push(h.Range);
    const from = range && h.Range && h['If-Range'] === etag ? Number(/bytes=(\d+)-/.exec(h.Range)![1]) : 0;
    const cut = cuts.shift();
    const body = new ReadableStream<Uint8Array>({
      start(c) {
        if (cut !== undefined) { c.enqueue(FILE.slice(from, cut)); setTimeout(() => c.error(new TypeError('network error')), 0); } else { c.enqueue(FILE.slice(from)); c.close(); }
      },
    });
    return new Response(body, { status: from ? 206 : 200, headers: { etag, 'content-length': String(FILE.length - from) } });
  });
  return { get, asked };
}
const bytes = async (b: Blob) => new Uint8Array(await b.arrayBuffer());

describe('fetchResuming', () => {
  it('끊기면 받은 데서 이어받아 원본과 같다', async () => {
    const r = robot({ cuts: [300, 700] });
    expect(await bytes(await fetchResuming(r.get, { waitMs: 0 }))).toEqual(FILE);
    expect(r.asked).toEqual([undefined, 'bytes=300-', 'bytes=700-']);
  });
  it('이어받기를 모르는 로봇이면 첫 바이트부터 새로 — 앞부분이 두 번 붙지 않는다', async () => {
    const r = robot({ cuts: [300], range: false });
    expect(await bytes(await fetchResuming(r.get, { waitMs: 0 }))).toEqual(FILE);
  });
  it('마지막 바이트까지 받고 끊긴 것은 다 받은 것이다', async () => {
    const r = robot({ cuts: [1000] });
    expect(await bytes(await fetchResuming(r.get, { waitMs: 0 }))).toEqual(FILE);
    expect(r.asked).toHaveLength(1);
  });
  it('더 못 받는 채 5번 실패하면 그만둔다', async () => {
    const get = vi.fn(async () => { throw new TypeError('failed'); });
    await expect(fetchResuming(get, { waitMs: 0 })).rejects.toThrow('failed');
    expect(get).toHaveBeenCalledTimes(5);
  });
  it('없는 파일(404)·취소는 다시 하지 않는다', async () => {
    const get = vi.fn(async () => new Response('x', { status: 404 }));
    await expect(fetchResuming(get, { waitMs: 0 })).rejects.toBeInstanceOf(DownloadStatusError);
    expect(get).toHaveBeenCalledTimes(1);
    const ctl = new AbortController();
    const slow = vi.fn(async (_h: Record<string, string>, s: AbortSignal) => { ctl.abort(); s.throwIfAborted(); return new Response(''); });
    await expect(fetchResuming(slow, { waitMs: 0, signal: ctl.signal })).rejects.toMatchObject({ name: 'AbortError' });
    expect(slow).toHaveBeenCalledTimes(1);
  });
});

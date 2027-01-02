import { idleAbort } from './idleAbort';

const IDLE_MS = 30_000;
const MAX_TRIES = 5;
const PART = 8 * 1024 * 1024;

export class DownloadStatusError extends Error {
  constructor(public status: number) { super(`HTTP ${status}`); this.name = 'DownloadStatusError'; }
}

export async function fetchResuming(
  get: (headers: Record<string, string>, signal: AbortSignal) => Promise<Response>,
  { signal, onProgress, type, waitMs = 1000 }: { signal?: AbortSignal; onProgress?: (got: number) => void; type?: string; waitMs?: number } = {},
): Promise<Blob> {
  let parts: Blob[] = [];
  let got = 0, total = -1, etag = '';
  for (let tries = 0; ;) {
    const ctl = new AbortController();
    const stop = () => ctl.abort();
    if (signal?.aborted) stop();
    signal?.addEventListener('abort', stop);
    const idle = idleAbort(ctl, IDLE_MS);
    const before = got;
    try {
      const res = await get(got ? { Range: `bytes=${got}-`, ...(etag ? { 'If-Range': etag } : {}) } : {}, ctl.signal);
      if (!res.ok || !res.body) throw new DownloadStatusError(res.status);
      if (got && res.status !== 206) { parts = []; got = 0; }
      etag = res.headers.get('etag') ?? '';
      const length = Number(res.headers.get('content-length') ?? NaN);
      total = Number.isFinite(length) ? got + length : -1;
      const reader = res.body.getReader();
      let buf: Uint8Array[] = [], n = 0;
      const flush = () => { if (n) parts.push(new Blob(buf as BlobPart[])); buf = []; n = 0; };
      try {
        for (;;) {
          const { done, value } = await reader.read();
          if (done) break;
          idle.kick();
          buf.push(value); n += value.byteLength; got += value.byteLength;
          if (n >= PART) flush();
          onProgress?.(got);
        }
      } finally { flush(); }
      if (total >= 0 && got < total) throw new Error(`${got} / ${total} B`);
      return new Blob(parts, { type });
    } catch (e) {
      if (total >= 0 && got === total && got > 0) return new Blob(parts, { type });
      if (signal?.aborted || e instanceof DownloadStatusError) throw e;
      if (got > before) tries = 0;
      if (++tries >= MAX_TRIES) throw idle.fired ? new Error(`응답 없음(${IDLE_MS / 1000}s)`) : e;
      await new Promise((r) => setTimeout(r, waitMs * tries));
    } finally {
      idle.stop();
      signal?.removeEventListener('abort', stop);
    }
  }
}

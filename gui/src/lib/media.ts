import { create } from 'zustand';
import { rest, type LogFileEntry, type AudioRecordSource, type MediaKind } from '@/lib/rest';
import { useRobot } from '@/store/robot';
import { t } from '@/lib/i18n';
import { webrtcClient } from '@/lib/webrtcClient';
import { onStreamerCommandReady, whenStreamerReady } from '@/lib/commandBus';
import { isDemo } from '@/lib/demoFlag';
import { resolveEndpoints } from '@/lib/resolveEndpoints';
import { assetBytes } from '@/lib/assetBytes';
import { ptt, usePtt, applyAudioReadback } from '@/lib/ptt';
import { Buffer } from 'buffer';
import type { BundledSound } from '@/lib/sounds';
import { useViewport } from '@/store/viewport';
import { ptz } from '@/lib/vision';
import { drawing3d, recordViewOf, resume3dFrames, start3dFrames, stop3dFrames } from '@/lib/viewRecord';
import { restErrorText } from '@/lib/errorText';

export type { MediaKind } from '@/lib/rest';

export async function streamerReady(ip: string) {
  if (isDemo()) return;
  if (!ip) throw new Error(t('로봇에 연결되지 않았습니다'));
  webrtcClient.ensureConnected(resolveEndpoints(ip, useRobot.getState().visionIp).vision);
  if (!(await whenStreamerReady(8000))) throw new Error(t('영상 서버에 연결하지 못했습니다 — 로봇의 비전이 켜져 있는지 확인해주세요'));
}

type ListState = {
  files: LogFileEntry[];
  loading: boolean;
  loaded: boolean;
  error: string | null;
};

const emptyList: ListState = { files: [], loading: false, loaded: false, error: null };

export type ShotResult = { at: number; ok: boolean; msg: string; sec?: MediaKind };

type MediaState = {
  lists: Record<MediaKind, ListState>;
  recordingPath: string | null;
  recordingSince: number;
  recordingSource: AudioRecordSource;
  recordingResumed: boolean;
  playingPath: string | null;
  loop: boolean;
  shooting: boolean;
  videoSince: number;
  videoStart: number;
  videoBusy: boolean;
  lastShot: ShotResult | null;
  lastRecQuiet: { path: string; source: AudioRecordSource; dbfs: number } | null;
  soundBusy: string | null;
  setLoop: (v: boolean) => void;
  setRecordingSource: (v: AudioRecordSource) => void;
};

export const useMedia = create<MediaState>((set) => ({
  lists: { photo: emptyList, clip: emptyList, archive: emptyList, audio: emptyList },
  recordingPath: null,
  recordingSince: 0,
  recordingSource: 'uplink',
  recordingResumed: false,
  playingPath: null,
  loop: false,
  shooting: false,
  videoSince: 0,
  videoStart: 0,
  videoBusy: false,
  lastShot: null,
  lastRecQuiet: null,
  soundBusy: null,
  setLoop: (v) => set({ loop: v }),
  setRecordingSource: (v) => set({ recordingSource: v }),
}));

function patchList(kind: MediaKind, patch: Partial<ListState>) {
  useMedia.setState((s) => ({ lists: { ...s.lists, [kind]: { ...s.lists[kind], ...patch } } }));
}

function newestFirst(files: LogFileEntry[]): LogFileEntry[] {
  return [...files].sort((a, b) => b.mtime - a.mtime);
}

export const SOUNDS_REV = 2;
export const soundPath = (s: Pick<BundledSound, 'id'>) => `library/${s.id}-r${SOUNDS_REV}.wav`;

export function staleSoundPaths(id: string, current: string, paths: string[]): string[] {
  const re = new RegExp(`^library/${id.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}(-r\\d+)?\\.wav$`);
  return paths.filter((p) => p !== current && re.test(p));
}

export const SILENT_DBFS = -58;

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

let playEndTimer: ReturnType<typeof setTimeout> | null = null;

let settle: ReturnType<typeof setTimeout> | null = null;

export const media = {
  async refresh(kind: MediaKind) {
    const ip = useRobot.getState().ip;
    if (!ip) { patchList(kind, { error: t('로봇에 연결되지 않았습니다'), loaded: true }); return; }
    patchList(kind, { loading: true, error: null });
    try {
      const r = await rest.mediaList(ip, kind);
      const files = newestFirst(r?.files ?? []);
      patchList(kind, { files, loading: false, loaded: true, error: null });
      if (kind === 'clip' && useMedia.getState().videoSince === 0 && files.some((f) => f.recording)) {
        if (settle) clearTimeout(settle);
        settle = setTimeout(() => { void media.refresh('clip'); }, 3000);
      }
    } catch (e) {
      patchList(kind, { loading: false, loaded: true, error: describe(e) });
    }
  },

  async snapshot(label?: string, opts?: { ptz?: boolean }): Promise<ShotResult> {
    const cur = useMedia.getState();
    if (cur.shooting) return cur.lastShot ?? { at: Date.now(), ok: false, msg: '' };
    useMedia.setState({ shooting: true });
    const ip = useRobot.getState().ip;
    let res: ShotResult;
    try {
      await streamerReady(ip);
      const before = await rest.mediaList(ip, 'photo').then((r) => new Set((r?.files ?? []).map((f) => f.path)), () => null);
      await rest.snapshotSave(ip, label);
      if (opts?.ptz) await ptz.snapshot();
      if (isDemo()) {
        res = { at: Date.now(), ok: true, msg: t('사진을 저장했습니다'), sec: 'photo' };
      } else {
        let fresh = 0;
        let ptzFresh = false;
        for (const wait of opts?.ptz ? [350, 900, 1500] : [350, 900]) {
          await sleep(wait);
          await media.refresh('photo');
          const got = useMedia.getState().lists.photo.files.filter((f) => before && !before.has(f.path));
          fresh = got.length;
          ptzFresh = got.some((f) => prefixOf(f.path) === 'ptz');
          if (fresh > 0 && (!opts?.ptz || ptzFresh)) break;
        }
        res = fresh > 0
          ? { at: Date.now(), ok: true, sec: 'photo',
              msg: opts?.ptz && !ptzFresh ? t('사진을 저장했습니다 — PTZ 원본은 받지 못했습니다') : t('사진을 저장했습니다') }
          : { at: Date.now(), ok: false, msg: t('사진이 저장되지 않았습니다 — 카메라 영상이 들어오는지 확인해주세요') };
      }
    } catch (e) {
      res = { at: Date.now(), ok: false, msg: restErrorText(e) };
    }
    useMedia.setState({ shooting: false, lastShot: res });
    return res;
  },

  async toggleVideo(): Promise<ShotResult> {
    const cur = useMedia.getState();
    if (cur.videoBusy) return cur.lastShot ?? { at: Date.now(), ok: false, msg: '' };
    const ip = useRobot.getState().ip;
    const starting = cur.videoSince === 0;
    useMedia.setState({ videoBusy: true });
    let res: ShotResult;
    try {
      await streamerReady(ip);
      const view = starting ? recordViewOf(useViewport.getState().key) : undefined;
      if (!starting) stop3dFrames();
      if (view === 0 && !await drawing3d()) throw new Error(t('3D 화면이 보일 때만 녹화할 수 있습니다 — 제어 화면의 [촬영]에서 녹화해 주세요'));
      const r = await rest.videoRecord(ip, starting ? 'start' : 'stop', view);
      if (starting) {
        if (view === 0) start3dFrames(ip, r?.since);
        const now = Date.now();
        const ran = r?.since && r.timestamp ? Math.max(0, Date.parse(r.timestamp) - r.since) : 0;
        useMedia.setState({ videoSince: r?.since && r.since > 0 ? r.since : now, videoStart: now - ran });
        res = { at: Date.now(), ok: true, msg: t('영상 녹화를 시작했습니다') };
      } else {
        const since = cur.videoSince;
        useMedia.setState({ videoSince: 0 });
        res = { at: Date.now(), ok: true, msg: t('영상을 저장했습니다'), sec: 'clip' };
        setTimeout(() => {
          void media.refresh('clip').then(() => {
            const got = useMedia.getState().lists.clip.files.some((f) => f.mtime >= since - 2000);
            if (!got) useMedia.setState({ lastShot: { at: Date.now(), ok: false, msg: t('녹화 파일이 보이지 않습니다 — 잠시 뒤 목록을 새로 고쳐 보세요') } });
          });
        }, 2500);
      }
    } catch (e) {
      const failed = starting ? t('녹화를 시작하지 못했습니다') : t('녹화를 멈추지 못했습니다');
      const why = (e as { body?: { error?: string } })?.body?.error;
      const m = why ?? (e as Error)?.message ?? '';
      if (!starting && /not recording/.test(m)) useMedia.setState({ videoSince: 0 });
      if (starting) stop3dFrames();
      res = { at: Date.now(), ok: false, msg:
        /event ring disabled/.test(m) ? t('로봇의 블랙박스 녹화가 꺼져 있어 녹화할 수 없습니다')
        : /no camera encoder/.test(m) ? t('카메라 녹화를 시작하지 못했습니다 — 카메라 영상이 들어오는지 확인해주세요')
        : /not recording/.test(m) ? t('이미 녹화가 멈춰 있습니다')
        : /PTZ camera is not connected/.test(m) ? t('PTZ 카메라가 연결되어 있지 않아 녹화할 수 없습니다')
        : /not enough robot storage/.test(m) ? t('로봇 저장 공간이 부족해 녹화할 수 없습니다 — 보관함에서 지난 영상을 지워 주세요')
        : why ? `${failed} — ${restErrorText(why)}` : m ? restErrorText(e) : failed };
    }
    useMedia.setState({ videoBusy: false, lastShot: res });
    return res;
  },

  async syncVideo() {
    const { videoSince: was, videoStart, videoBusy } = useMedia.getState();
    if (videoBusy || isDemo()) return;
    const ip = useRobot.getState().ip;
    const s = await rest.videoRecordStatus(ip).catch(() => null);
    if (typeof s?.recording !== 'boolean' || useMedia.getState().videoBusy) return;
    if (s.recording) {
      if (s.view === 0 && useRobot.getState().isMine) void resume3dFrames(ip, s.since);
      const start = Date.now() - s.seconds * 1000;
      if (s.since !== was || Math.abs(start - videoStart) > 1500) useMedia.setState({ videoSince: s.since, videoStart: start });
      return;
    }
    if (!was) return;
    stop3dFrames();
    useMedia.setState({ videoSince: 0, ...(s.error ? { lastShot: { at: Date.now(), ok: false, msg: videoStopReason(s.error), sec: 'clip' as const } } : {}) });
    void media.refresh('clip');
  },

  async startRecord(source: AudioRecordSource) {
    const ip = useRobot.getState().ip;
    await streamerReady(ip);
    useMedia.setState({ lastRecQuiet: null });
    await ptt.refreshStatus();
    if (useMedia.getState().recordingPath != null) return;
    const r = await rest.audioRecord(ip, 'start', source);
    useMedia.setState({ recordingPath: r?.path ?? r?.audio?.recording_path ?? '', recordingSince: Date.now(), recordingSource: source, recordingResumed: false });
    applyAudioReadback(r?.audio);
    if (source === 'uplink' && !isDemo()) {
      const m = await ptt.setCapture(true);
      if (m !== 'ok') {
        const s = await rest.audioRecord(ip, 'stop').catch(() => null);
        useMedia.setState({ recordingPath: null, recordingSince: 0 });
        applyAudioReadback(s?.audio);
        throw new Error(m === 'denied' ? t('마이크 권한이 없습니다 — 앱 설정에서 허용해주세요') : t('녹음을 시작하지 못했습니다'));
      }
    }
  },

  async stopRecord() {
    const ip = useRobot.getState().ip;
    let r;
    try {
      await streamerReady(ip);
      r = await rest.audioRecord(ip, 'stop');
    } finally {
      void ptt.setCapture(false);
    }
    const quiet = r?.path && r.rms_dbfs != null && r.rms_dbfs < SILENT_DBFS ? { path: r.path, source: recordSourceOf(r.path), dbfs: r.rms_dbfs } : null;
    useMedia.setState({ recordingPath: null, recordingSince: 0, lastRecQuiet: quiet });
    applyAudioReadback(r?.audio);
    await media.refresh('audio');
  },

  async play(file: LogFileEntry, loop = useMedia.getState().loop) {
    const ip = useRobot.getState().ip;
    if (useMedia.getState().playingPath === file.path) { await media.stopPlay(); return; }
    await streamerReady(ip);
    await rest.audioPlay(ip, file.path, loop);
    useMedia.setState({ playingPath: file.path });
    if (playEndTimer) clearTimeout(playEndTimer);
    playEndTimer = null;
    if (!loop) {
      const ms = clipSeconds(file.size) * 1000 + 400;
      playEndTimer = setTimeout(() => {
        if (useMedia.getState().playingPath === file.path) useMedia.setState({ playingPath: null });
      }, ms);
    }
  },

  async playSound(s: BundledSound, loop?: boolean) {
    const path = soundPath(s);
    if (useMedia.getState().playingPath === path) { await media.stopPlay(); return; }
    const name = path.replace(/^library\//, '').replace(/\.wav$/, '.mp3');
    await media.playLibrary(path, s.id, async () => new Uint8Array(await assetBytes(s.asset)), name, loop);
    const stale = staleSoundPaths(s.id, path, useMedia.getState().lists.audio.files.map((f) => f.path));
    if (stale.length) void rest.mediaDelete(useRobot.getState().ip, 'audio', stale).catch(() => {});
  },

  async uploadUserFile(name: string, bytes: Uint8Array): Promise<string> {
    if (bytes.byteLength > MAX_UPLOAD) throw new Error(t('파일이 너무 큽니다 — 10 MB 이하만 올릴 수 있습니다'));
    const ip = useRobot.getState().ip;
    await streamerReady(ip);
    useMedia.setState({ soundBusy: 'upload' });
    try {
      const path = await uploadBytes(ip, userSoundName(name), bytes);
      await media.refresh('audio');
      return path;
    } finally {
      useMedia.setState({ soundBusy: null });
    }
  },

  async playLibrary(path: string, busyKey: string, load: () => Promise<Uint8Array>, uploadName: string, loop?: boolean) {
    await media.play(await media.ensureLibrary(path, busyKey, load, uploadName), loop);
  },

  async ensureLibrary(path: string, busyKey: string, load: () => Promise<Uint8Array>, uploadName: string): Promise<LogFileEntry> {
    const ip = useRobot.getState().ip;
    await streamerReady(ip);
    const find = () => useMedia.getState().lists.audio.files.find((f) => f.path === path);
    await media.refresh('audio');
    if (!find()) {
      useMedia.setState({ soundBusy: busyKey });
      try {
        await uploadBytes(ip, uploadName, await load());
        await media.refresh('audio');
      } finally {
        useMedia.setState({ soundBusy: null });
      }
    }
    const f = find();
    if (!f) throw new Error(t('로봇에 소리를 올리지 못했습니다'));
    return f;
  },

  async ensureSound(s: BundledSound): Promise<string> {
    const path = soundPath(s);
    const name = path.replace(/^library\//, '').replace(/\.wav$/, '.mp3');
    return (await media.ensureLibrary(path, s.id, async () => new Uint8Array(await assetBytes(s.asset)), name)).path;
  },

  async deleteFiles(kind: MediaKind, paths: string[]): Promise<number> {
    const ip = useRobot.getState().ip;
    if (paths.includes(useMedia.getState().playingPath ?? '')) await media.stopPlay();
    let skipped = 0;
    try {
      for (let i = 0; i < paths.length; i += 200) {
        const r = await rest.mediaDelete(ip, kind, paths.slice(i, i + 200));
        skipped += r?.skipped?.length ?? 0;
      }
    } finally {
      await media.refresh(kind);
    }
    return skipped;
  },

  async stopPlay() {
    const ip = useRobot.getState().ip;
    await streamerReady(ip);
    await rest.audioPlayStop(ip);
    if (playEndTimer) { clearTimeout(playEndTimer); playEndTimer = null; }
    useMedia.setState({ playingPath: null });
  },
};

const MAX_UPLOAD = 10 * 1024 * 1024;
const UPLOAD_CHUNK = 48 * 1024;

async function uploadBytes(ip: string, name: string, bytes: Uint8Array): Promise<string> {
  let path = '';
  for (let off = 0; off < bytes.byteLength; off += UPLOAD_CHUNK) {
    const part = bytes.subarray(off, Math.min(off + UPLOAD_CHUNK, bytes.byteLength));
    const r = await rest.audioUpload(ip, { name, offset: off, total: bytes.byteLength, data: Buffer.from(part).toString('base64') });
    if (r?.path) path = r.path;
  }
  if (!path) throw new Error(t('로봇에 소리를 올리지 못했습니다'));
  return path;
}

export function userSoundName(name: string): string {
  const base = name.replace(/\.[^./\\]*$/, '').replace(/[^0-9A-Za-z가-힣_-]+/g, '_').replace(/^_+|_+$/g, '').slice(0, 60);
  const ext = (/\.([0-9A-Za-z]{1,5})$/.exec(name)?.[1] ?? 'bin').toLowerCase();
  return `my-${base || 'sound'}.${ext}`;
}

function describe(e: unknown): string {
  const name = (e as { name?: string } | null)?.name;
  if (name === 'RemoteUnsupportedError') {
    return t('원격(중계) 연결에서는 파일 목록을 받을 수 없습니다 — 같은 망에서 직접 연결해주세요');
  }
  const msg = (e as { message?: string } | null)?.message;
  return msg ? `${t('목록을 받지 못했습니다')} — ${restErrorText(e)}` : t('목록을 받지 못했습니다');
}


export function videoFiles(files: LogFileEntry[], since = 0): LogFileEntry[] {
  return files.filter((f) => f.path.endsWith('.mp4') && !(since && f.mtime >= since - 2000 && !f.recording && f.duration == null));
}

function videoStopReason(error: string): string {
  return /limit/.test(error) ? t('30분이 되어 녹화를 마쳤습니다')
    : /storage/.test(error) ? t('로봇 저장 공간이 부족해 녹화를 멈췄습니다 — 지난 영상을 지워 주세요')
    : /no video/.test(error) ? t('카메라 영상이 들어오지 않아 녹화를 멈췄습니다')
    : /writer/.test(error) ? t('로봇이 영상을 파일로 쓰지 못해 녹화를 멈췄습니다')
    : `${t('녹화가 멈췄습니다')} — ${error}`;
}

let videoWatch: ReturnType<typeof setInterval> | null = null;
useMedia.subscribe((s) => {
  if ((s.videoSince !== 0) === (videoWatch !== null)) return;
  if (videoWatch) clearInterval(videoWatch);
  videoWatch = s.videoSince !== 0 ? setInterval(() => { void media.syncVideo(); }, 5000) : null;
});
let audioWatch: ReturnType<typeof setInterval> | null = null;
useMedia.subscribe((s) => {
  const busy = s.playingPath !== null || s.recordingPath !== null;
  if (busy === (audioWatch !== null)) return;
  if (audioWatch) clearInterval(audioWatch);
  audioWatch = busy ? setInterval(() => ptt.refreshStatus(), 5000) : null;
});
onStreamerCommandReady(() => { void media.syncVideo(); });

export function humanSize(bytes: number): string {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(0)} KB`;
  if (bytes < 1024 * 1024 * 1024) return `${(bytes / 1024 / 1024).toFixed(1)} MB`;
  return `${(bytes / 1024 / 1024 / 1024).toFixed(2)} GB`;
}

export function clipSeconds(bytes: number): number {
  return Math.max(0, (bytes - 44) / (48000 * 2));
}

export function mmss(sec: number): string {
  const s = Math.max(0, Math.floor(sec));
  const [h, m] = [Math.floor(s / 3600), Math.floor(s / 60) % 60];
  return `${h ? `${h}:${String(m).padStart(2, '0')}` : m}:${String(s % 60).padStart(2, '0')}`;
}

export function stampParts(path: string): { day: string; time: string; key: string } | null {
  const m = /(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})/.exec(path);
  if (!m) return null;
  return { day: `${m[1]}${m[2]}${m[3]}`, time: `${m[4]}:${m[5]}:${m[6]}`, key: `${m[1]}${m[2]}${m[3]}_${m[4]}${m[5]}${m[6]}` };
}

export function prefixOf(path: string): string {
  const base = path.split('/').pop() ?? '';
  return base.split('_')[0] ?? '';
}

export const recordSourceOf = (path: string): AudioRecordSource => (prefixOf(path) === 'mic' ? 'mic' : 'uplink');

export type Capture = {
  key: string; day: string; time: string; mtime: number;
  front?: LogFileEntry; rear?: LogFileEntry; other: LogFileEntry[];
};

export function groupCaptures(files: LogFileEntry[]): Capture[] {
  const by = new Map<string, Capture>();
  for (const f of files) {
    const st = stampParts(f.path);
    const key = st?.key ?? f.path;
    let cap = by.get(key);
    if (!cap) {
      cap = { key, day: st?.day ?? '', time: st?.time ?? '', mtime: f.mtime, other: [] };
      by.set(key, cap);
    }
    cap.mtime = Math.max(cap.mtime, f.mtime);
    const p = prefixOf(f.path);
    if (p === 'front' && !cap.front) cap.front = f;
    else if (p === 'rear' && !cap.rear) cap.rear = f;
    else cap.other.push(f);
  }
  return [...by.values()].sort((a, b) => b.mtime - a.mtime);
}

export function groupByDay<T>(items: T[], dayOf: (x: T) => string): { day: string; items: T[] }[] {
  const out: { day: string; items: T[] }[] = [];
  for (const it of items) {
    const d = dayOf(it);
    const last = out[out.length - 1];
    if (last && last.day === d) last.items.push(it);
    else out.push({ day: d, items: [it] });
  }
  return out;
}

export function dayLabel(day: string, now = new Date()): string {
  if (!/^\d{8}$/.test(day)) return t('날짜 미상');
  const d = new Date(Number(day.slice(0, 4)), Number(day.slice(4, 6)) - 1, Number(day.slice(6, 8)));
  const today = new Date(now.getFullYear(), now.getMonth(), now.getDate());
  const diff = Math.round((today.getTime() - d.getTime()) / 86400000);
  if (diff === 0) return t('오늘');
  if (diff === 1) return t('어제');
  const wd = [t('일'), t('월'), t('화'), t('수'), t('목'), t('금'), t('토')][d.getDay()];
  return `${d.getMonth() + 1}/${d.getDate()} (${wd})`;
}

usePtt.subscribe((s) => {
  const { recordingPath, recordingSince } = useMedia.getState();
  const path = s.status?.recording === false ? null : s.status?.recording_path || recordingPath;
  if (path === recordingPath) return;
  if (recordingPath != null) {
    if (Date.now() - recordingSince < 3000) return;
    void ptt.setCapture(false);
  }
  if (path) void resumeRecord(path);
  else {
    const full = Date.now() - recordingSince > 30 * 60_000 - 5000;
    useMedia.setState({ recordingPath: null, recordingSince: 0, ...(full ? { lastShot: { at: Date.now(), ok: true, msg: t('30분이 되어 녹음을 마쳤습니다'), sec: 'audio' as const } } : {}) });
    void media.refresh('audio');
  }
});

usePtt.subscribe((s, prev) => {
  if (s.status === prev.status || typeof s.status?.playing !== 'boolean') return;
  const path = (s.status.playing && s.status.playing_path) || null;
  if (path !== useMedia.getState().playingPath) useMedia.setState({ playingPath: path });
});
async function resumeRecord(path: string) {
  useMedia.setState({ recordingPath: path, recordingSince: Date.now(), recordingResumed: true });
  await media.refresh('audio');
  const f = useMedia.getState().lists.audio.files.find((x) => x.path === path);
  if (f && useMedia.getState().recordingPath === path) useMedia.setState({ recordingSince: Date.now() - clipSeconds(f.size) * 1000 });
}

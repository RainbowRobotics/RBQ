import { beforeEach, describe, expect, it, vi } from 'vitest';

const fs = vi.hoisted(() => ({
  files: new Map<string, number>(),
  text: new Map<string, string>(),
  plan: {} as Record<string, { status: number; size: number; expected: number; throws?: string }>,
  moveGate: null as Promise<void> | null,
  moving: 0,
}));

vi.mock('react-native', () => ({ Platform: { OS: 'android' } }));
vi.mock('expo-constants', () => ({ default: { expoConfig: { extra: {} } } }));
vi.mock('@/lib/desktopBridge', () => ({ isDesktop: () => false }));
vi.mock('./fileStream', () => ({ openFileStream: vi.fn() }));
vi.mock('@/lib/i18n', () => ({ t: (k: string) => k }));
vi.mock('expo-intent-launcher', () => ({}));
vi.mock('@/store/robot', () => ({ useRobot: {} }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: {} }));
vi.mock('expo-file-system/legacy', () => ({
  cacheDirectory: 'cache/',
  documentDirectory: 'pkgs/',
  createDownloadResumable: vi.fn((url: string, dest: string, _o: unknown, cb: (p: unknown) => void, resumeData?: string) => ({
    downloadAsync: async () => {
      const r = fs.plan[url.split('/').pop()!] ?? { status: 403, size: 0, expected: 0 };
      const from = resumeData ? Number(resumeData) : 0;
      if (r.throws) { fs.files.set(dest, from + r.size); throw new Error(r.throws); }
      fs.files.set(dest, from + r.size);
      cb({ totalBytesWritten: from + r.size, totalBytesExpectedToWrite: r.expected });
      return { status: r.status };
    },
    cancelAsync: async () => {},
  })),
  deleteAsync: async (uri: string) => { fs.files.delete(uri); fs.text.delete(uri); },
  getInfoAsync: async (uri: string) => ({ exists: fs.files.has(uri), size: fs.files.get(uri) ?? 0 }),
  moveAsync: async ({ from, to }: { from: string; to: string }) => {
    fs.moving++;
    if (fs.moveGate) await fs.moveGate;
    fs.files.set(to, fs.files.get(from)!); fs.files.delete(from);
  },
  writeAsStringAsync: async (uri: string, v: string) => { fs.files.set(uri, 1); fs.text.set(uri, v); },
  readDirectoryAsync: async () => [],
  readAsStringAsync: async (uri: string) => { if (!fs.text.has(uri)) throw new Error('no file'); return fs.text.get(uri)!; },
}));

import { createDownloadResumable } from 'expo-file-system/legacy';
import { Platform } from 'react-native';
import { cacheId, downloadFirmware, coreSystemOf, fileSidecars, groupSaved, savedToSend, parseSidecars, pickPackage, pkgCandidates, LEGACY_SYSTEM, type FwRelease } from './firmwareRelease';
import { otaTransfer, packageMismatch } from './ota';

const rel: FwRelease = { tag: 'v1.2610.0', version: '1.2610.0', publishedAt: '', latest: true, channel: 'release' };
const ZIP = 'RBQ-v1.2610.0.zip';
const TAR = 'RBQ-v1.2610.0.tar.gz';
const CORE24 = 'core-v1.2610.0-u24-x86_64.rbq';
const CORE22 = 'core-v1.2610.0-u22-x86_64.rbq';
const ALL_CORES = ['u22-x86_64', 'u22-aarch64', 'u24-x86_64', 'u24-aarch64'].map((sys) => `core-v1.2610.0-${sys}.rbq`);
const parts = () => [...fs.files.keys()].filter((k) => k.endsWith('.part'));

beforeEach(() => {
  fs.files.clear();
  fs.text.clear();
  fs.moveGate = null;
  fs.moving = 0;
  fs.text.clear();
  fs.plan = {
    [ZIP]: { status: 200, size: 100, expected: 100 },
    [TAR]: { status: 200, size: 80, expected: 80 },
    [CORE24]: { status: 200, size: 50, expected: 50 },
  };
  vi.mocked(createDownloadResumable).mockClear();
  sidecars.clear();
  vi.stubGlobal('fetch', vi.fn(async (url: string) => {
    const body = sidecars.get(decodeURIComponent(url).split('/').pop()!);
    return { ok: body != null, status: body != null ? 200 : 404, text: async () => body ?? '' };
  }));
});
const sidecars = new Map<string, string>();
const SHA = 'ab'.repeat(32);
const SIG = `${'A'.repeat(86)}==`;

describe('downloadFirmware (네이티브)', () => {
  it('다 받으면 제 이름으로 남고 .part 는 없다', async () => {
    const f = await downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done;
    expect(f.name).toBe(ZIP);
    expect(fs.files.get(`pkgs/${ZIP}`)).toBe(100);
    expect(fs.files.get(`pkgs/${TAR}`)).toBe(80);
    expect(parts()).toEqual([]);
  });

  it('알린 크기보다 덜 받고 오류 없이 끝나면 제 이름으로 두지 않고, 조각은 남겨 다음에 이어 받는다', async () => {
    fs.plan[ZIP] = { status: 200, size: 60, expected: 100 };
    await expect(downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done).rejects.toThrow('끊겼습니다');
    expect(fs.files.has(`pkgs/${ZIP}`)).toBe(false);
    expect(parts()).toEqual([`pkgs/${ZIP}.part`]);
    fs.plan[ZIP] = { status: 206, size: 40, expected: 100 };
    await downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done;
    expect(vi.mocked(createDownloadResumable).mock.calls.at(-2)?.[4]).toBe('60');
    expect(fs.files.get(`pkgs/${ZIP}`)).toBe(100);
    expect(parts()).toEqual([]);
  });

  it('구형 로봇용 두 개를 받으면 진행에 몇 번째인지 실린다', async () => {
    const parts = new Set<string>();
    await downloadFirmware(rel, (_w, _t, p) => { if (p) parts.add(`${p.i}/${p.n}`); }, LEGACY_SYSTEM).done;
    expect([...parts]).toEqual(['1/2', '2/2']);
  });

  it('망 오류로 끊기면 조각을 남기고 이어 받는다고 알린다', async () => {
    fs.plan[ZIP] = { status: 0, size: 30, expected: 100, throws: 'socket closed' };
    await expect(downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done).rejects.toThrow('이어 받습니다');
    expect(parts()).toEqual([`pkgs/${ZIP}.part`]);
  });

  it('서버가 Range 를 무시하고(200) 처음부터 주면 붙은 것을 버리고 새로 받는다', async () => {
    fs.plan[ZIP] = { status: 200, size: 60, expected: 100 };
    await expect(downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done).rejects.toThrow();
    fs.plan[ZIP] = { status: 200, size: 100, expected: 100 };
    await downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done;
    expect(fs.files.get(`pkgs/${ZIP}`)).toBe(100);
  });

  it('다른 빌드의 조각에는 이어 붙이지 않는다', async () => {
    fs.plan[ZIP] = { status: 200, size: 60, expected: 100 };
    await expect(downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done).rejects.toThrow();
    fs.text.set(`pkgs/${ZIP}.part.src`, 'other-build');
    fs.plan[ZIP] = { status: 200, size: 100, expected: 100 };
    vi.mocked(createDownloadResumable).mockClear();
    await downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done;
    expect(vi.mocked(createDownloadResumable).mock.calls[0][4]).toBeUndefined();
  });

  it('서버가 크기를 알리지 않으면(0) 크기 대조 없이 받는다', async () => {
    fs.plan[ZIP] = { status: 200, size: 60, expected: 0 };
    await downloadFirmware(rel, () => {}, LEGACY_SYSTEM).done;
    expect(fs.files.get(`pkgs/${ZIP}`)).toBe(60);
  });

  it('앞 파일을 옮기는 사이에 취소하면 다음 파일을 받기 시작하지 않는다', async () => {
    let open!: () => void;
    fs.moveGate = new Promise((r) => { open = r; });
    const dl = downloadFirmware(rel, () => {}, LEGACY_SYSTEM);
    await vi.waitFor(() => expect(fs.moving).toBe(1));
    dl.cancel();
    open();
    await expect(dl.done).rejects.toThrow('cancelled');
    expect(createDownloadResumable).toHaveBeenCalledTimes(1);
    expect(parts()).toEqual([]);
  });
});

describe('시스템별 패키지(core-*.rbq)', () => {
  const nightly: FwRelease = { tag: 'v1.2609.0-nightly.a8d05aea', version: '1.2609.0-nightly.a8d05aea',
    publishedAt: '2026-10-15', latest: true, channel: 'nightly',
    core: ['core-v1.2609.0-1016-u22-x86_64.rbq', 'core-v1.2609.0-1016-u24-x86_64.rbq'] };

  it('같은 날 나온 나이틀리 둘은 받음 표식이 다르다(날짜가 아니라 sha 든 태그)', () => {
    const later = { ...nightly, tag: 'v1.2609.0-nightly.b5635a91' };
    expect(cacheId(later)).not.toBe(cacheId(nightly));
  });

  it('이름 끝에서 시스템을 꺼낸다(나이틀리 날짜 포함)', () => {
    expect(coreSystemOf('core-v1.2609.0-1016-u24-aarch64.rbq')).toBe('u24-aarch64');
    expect(coreSystemOf(CORE24)).toBe('u24-x86_64');
    expect(coreSystemOf('RBQ-nightly.zip')).toBeNull();
  });

  it('후보: 구형 로봇이면 옛 것만, 모르면 시스템마다의 core 전부(그다음 옛 것), 알면 그 시스템의 core 만', () => {
    expect(pkgCandidates(rel, LEGACY_SYSTEM)).toEqual([ZIP, TAR]);
    expect(pkgCandidates(rel, undefined)).toEqual([...ALL_CORES, ZIP, TAR]);
    expect(pkgCandidates(nightly, undefined)).toEqual([...nightly.core!, 'RBQ-nightly.zip', 'RBQ-nightly.tar.gz']);
    expect(pkgCandidates(rel, 'u22-x86_64')).toEqual(['core-v1.2610.0-u22-x86_64.rbq']);
    expect(pkgCandidates(rel, 'u24-x86_64')).toEqual([CORE24]);
    expect(pkgCandidates(nightly, 'u24-x86_64')).toEqual(['core-v1.2609.0-1016-u24-x86_64.rbq']);
    expect(pkgCandidates(nightly, 'u24-aarch64')).toEqual([]);
  });

  it('받아 둔 것 중 24.04 로봇에는 옛 RBQ-* 를 고르지 않는다', () => {
    const files = [{ name: TAR }, { name: ZIP }];
    expect(pickPackage(files, rel, 'u24-x86_64')).toBeUndefined();
    expect(pickPackage([...files, { name: CORE24 }], rel, 'u24-x86_64')?.name).toBe(CORE24);
    expect(pickPackage(files, rel, LEGACY_SYSTEM)?.name).toBe(ZIP);
    expect(pickPackage(files, rel, undefined)?.name).toBe(ZIP);
    expect(pickPackage([...files, { name: CORE24 }], rel, undefined)?.name).toBe(CORE24);
    expect(pickPackage([{ name: TAR }, { name: CORE24 }], undefined, LEGACY_SYSTEM)?.name).toBe(TAR);
    expect(pickPackage([{ name: TAR }, { name: CORE24 }], undefined, 'u24-x86_64')?.name).toBe(CORE24);
  });

  it('24.04 로봇이면 core 하나만 받는다', async () => {
    const f = await downloadFirmware(rel, () => {}, 'u24-x86_64').done;
    expect(f).toMatchObject({ name: CORE24, size: 50 });
    expect(f.alts).toBeUndefined();
    expect(fs.files.has(`pkgs/${TAR}`)).toBe(false);
  });

  it('그 시스템 core 가 없는 버전이면 옛 것으로 물러서지 않고 거부한다', async () => {
    fs.plan['core-v1.2610.0-u22-x86_64.rbq'] = { status: 403, size: 0, expected: 0 };
    fs.plan[CORE24] = { status: 403, size: 0, expected: 0 };
    await expect(downloadFirmware(rel, () => {}, 'u24-x86_64').done).rejects.toThrow('u24-x86_64');
    await expect(downloadFirmware(rel, () => {}, 'u22-x86_64').done).rejects.toThrow('u22-x86_64');
    expect(fs.files.has(`pkgs/${ZIP}`)).toBe(false);
  });

  it('시스템을 모르면(붙어 본 적 없는 로봇) 시스템마다의 core 를 사이드카와 함께 다 받는다 — 없는 것은 건너뛴다', async () => {
    fs.plan[CORE22] = { status: 200, size: 40, expected: 40 };
    sidecars.set(`${CORE22}.sha256`, SHA); sidecars.set(`${CORE24}.sha256`, SHA);
    const seen = new Set<string>();
    const f = await downloadFirmware(rel, (_w, _t, p) => { if (p) seen.add(`${p.i}/${p.n}`); }).done;
    expect(f.name).toBe(CORE22);
    expect(f.alts?.map((x) => x.name)).toEqual([CORE24]);
    expect(fs.files.has(`pkgs/${CORE22}.sha256`)).toBe(true);
    expect(fs.files.has(`pkgs/${CORE24}.sha256`)).toBe(true);
    expect(fs.files.has(`pkgs/${ZIP}`)).toBe(false);
    expect([...seen]).toEqual(['1/4', '2/4', '3/4', '4/4']);
  });

  it('시스템을 모르는데 core 가 하나도 없는 버전(core 이전 릴리스)이면 옛 것으로 간다', async () => {
    delete fs.plan[CORE24];
    const f = await downloadFirmware(rel, () => {}).done;
    expect(f.name).toBe(ZIP);
    expect(f.alts?.map((x) => x.name)).toEqual([TAR]);
  });

  it('전송 전 대조 — 시스템이 맞지 않으면 사유를 준다', () => {
    expect(packageMismatch('RBQ-nightly.zip', 'u24-x86_64')).not.toBeNull();
    expect(packageMismatch('RBQ-nightly.zip', 'u22-x86_64')).not.toBeNull();
    expect(packageMismatch('RBQ-nightly.zip', undefined)).toBeNull();
    expect(packageMismatch('RBQ-nightly.tar.gz', 'u22-x86_64')).not.toBeNull();
    expect(packageMismatch('RBQ-nightly.tar.gz', undefined)).toBeNull();
    expect(packageMismatch(CORE24, 'u24-x86_64')).toBeNull();
    expect(packageMismatch(CORE24, 'u22-x86_64')).toMatch('u24-x86_64');
    expect(packageMismatch(CORE24, undefined)).not.toBeNull();
    expect(packageMismatch('my-notes.txt', 'u24-x86_64')).toBeNull();
  });
});

describe('사이드카(.sha256 · .sig) — 서명 3단계: 로봇은 .sig 없는 core 를 받지 않는다', () => {
  it('core 를 받으면 사이드카도 옆에 저장한다, 없으면 건너뛴다', async () => {
    sidecars.set(`${CORE24}.sha256`, `${SHA}\n`);
    const f = await downloadFirmware(rel, () => {}, 'u24-x86_64').done;
    expect(f.name).toBe(CORE24);
    expect(fs.files.has(`pkgs/${CORE24}.sha256`)).toBe(true);
    expect(fs.files.has(`pkgs/${CORE24}.sig`)).toBe(false);
  });

  const offline = async (): Promise<Response> => { throw new TypeError('Network request failed'); };

  it('본체를 다 받은 순간 망이 끊겨도(100% 를 보고 로봇 와이파이로 옮김) 서명까지 갖춰 남는다', async () => {
    sidecars.set(`${CORE24}.sha256`, SHA); sidecars.set(`${CORE24}.sig`, SIG);
    let open!: () => void;
    fs.moveGate = new Promise((r) => { open = r; });
    const dl = downloadFirmware(rel, () => {}, 'u24-x86_64');
    await vi.waitFor(() => expect(fs.moving).toBe(1));
    vi.stubGlobal('fetch', vi.fn(offline));
    open();
    expect(await fileSidecars(await dl.done)).toEqual({ sha256: SHA, signature: SIG });
  });

  it('서명을 못 받으면 본체를 받기 전에 실패한다 — 서명 없는 본체가 남지 않는다', async () => {
    const up = fetch;
    vi.stubGlobal('fetch', vi.fn(async (url: string) => (url.endsWith('.sig') ? offline() : up(url))));
    vi.useFakeTimers();
    try {
      const failed = expect(downloadFirmware(rel, () => {}, 'u24-x86_64').done).rejects.toThrow('다시 받으세요');
      await vi.advanceTimersByTimeAsync(3000);
      await failed;
      expect(fs.files.has(`pkgs/${CORE24}`)).toBe(false);
    } finally {
      vi.useRealTimers();
    }
  });

  it('모양이 틀린 값은 버린다 — 틀린 sha256 을 실으면 로봇이 멀쩡한 패키지를 거부한다', () => {
    expect(parseSidecars(`${SHA.toUpperCase()}  ${CORE24}\n`, `${SIG}\n`)).toEqual({ sha256: SHA, signature: SIG });
    expect(parseSidecars('abc', 'not base64')).toEqual({});
    expect(parseSidecars(null, undefined)).toEqual({});
  });

  it('따로 고른 .sig(USB·파일)를 실은 파일은 그것을 쓴다 — 고른 파일 옆은 못 읽는다', async () => {
    expect(await fileSidecars({ uri: 'file:///pkgs/picked.rbq', name: CORE24, sidecars: { signature: SIG } }))
      .toEqual({ signature: SIG });
  });

  it('core 가 아닌 파일도 직접 실은 사이드카는 그대로 쓴다', async () => {
    expect(await fileSidecars({ uri: 'blob:http://x/3', name: 'option-demo-v1.2611.0-u24-x86_64.rbo', sidecars: { sha256: SHA } }))
      .toEqual({ sha256: SHA });
  });

  it('스팀덱 앱 내 선택 창(/local/file)은 같은 폴더의 .sig 를 읽는다', async () => {
    (Platform as { OS: string }).OS = 'web';
    try {
      sidecars.set(`${CORE24}.sig`, `${SIG}\n`);
      const uri = `/local/file?path=${encodeURIComponent(`/run/media/deck/USB/${CORE24}`)}`;
      expect((await fileSidecars({ uri, name: CORE24 })).signature).toBe(SIG);
      expect(await fileSidecars({ uri: 'blob:http://x/1', name: CORE24 })).toEqual({});
    } finally {
      (Platform as { OS: string }).OS = 'android';
    }
  });
});

describe('otaTransfer — 받은 것 중 핸드셰이크가 알린 시스템에 맞는 것을 보낸다', () => {
  class FakeWs {
    static system: string | undefined;
    static sent: Record<string, unknown>[] = [];
    binaryType = '';
    onmessage: ((ev: { data: string }) => void) | null = null;
    onerror: (() => void) | null = null;
    onclose: (() => void) | null = null;
    constructor() {
      setTimeout(() => this.onmessage?.({ data: JSON.stringify({ type: 'connected', protocol: 2, system: FakeWs.system }) }), 0);
    }
    send(d: string) { FakeWs.sent.push(JSON.parse(d)); }
    close() {}
  }
  const f22 = { uri: `pkgs/${CORE22}`, name: CORE22, size: 40 };
  const f24 = { uri: `pkgs/${CORE24}`, name: CORE24, size: 50 };
  const SHA24 = 'cd'.repeat(32);
  beforeEach(() => {
    FakeWs.sent = [];
    vi.stubGlobal('WebSocket', FakeWs);
    fs.text.set(`pkgs/${CORE22}.sha256`, SHA);
    fs.text.set(`pkgs/${CORE24}.sha256`, SHA24);
    fs.text.set(`pkgs/${CORE24}.sig`, SIG);
  });

  it('24.04 로봇이면 대안 중 u24 core 를 그 사이드카와 함께 보낸다', async () => {
    FakeWs.system = 'u24-x86_64';
    const h = otaTransfer('192.168.0.10', f22, () => {}, [f24]);
    await vi.waitFor(() => expect(FakeWs.sent).toHaveLength(1));
    expect(FakeWs.sent[0]).toMatchObject({ type: 'start_transfer', fileName: CORE24, fileSize: 50, sha256: SHA24, signature: SIG });
    h.cancel(); await h.done.catch(() => {});
  });

  it('맞는 것이 없으면 보내지 않고 사유를 준다', async () => {
    FakeWs.system = 'u24-aarch64';
    const h = otaTransfer('192.168.0.10', f22, () => {}, [f24]);
    await expect(h.done).rejects.toThrow('u24-aarch64');
    expect(FakeWs.sent).toEqual([]);
  });
});

describe('본체를 따라가는 옵션 — 깔린 옵션의 같은 판도 같은 폴더에서 받아 둔다(11-10)', () => {
  const OPT = 'option-abc-v1.2610.0-u24-x86_64.rbo';
  const urls = () => vi.mocked(createDownloadResumable).mock.calls.map((c) => c[0] as string);

  it('옵션이 깔린 로봇이면 본체를 받은 뒤 같은 판 옵션도 받는다', async () => {
    fs.plan[OPT] = { status: 200, size: 7, expected: 7 };
    const f = await downloadFirmware(rel, () => {}, 'u24-x86_64', 'abc').done;
    expect(f.name).toBe(CORE24);
    expect(f.option).toMatchObject({ name: OPT, size: 7 });
    expect(fs.files.has(`pkgs/${OPT}`)).toBe(true);
    expect(urls().some((u) => u.endsWith(`/v1.2610.0/${OPT}`))).toBe(true);
  });

  it('그 판의 옵션 파일이 없으면 본체는 그대로 받고 option 은 비운다(보낼 때 알린다)', async () => {
    const f = await downloadFirmware(rel, () => {}, 'u24-x86_64', 'abc').done;
    expect(f.name).toBe(CORE24);
    expect(f.option).toBeUndefined();
  });

  it('옵션이 안 깔렸거나 시스템을 모르면 옵션을 찾지 않는다', async () => {
    fs.plan[OPT] = { status: 200, size: 7, expected: 7 };
    await downloadFirmware(rel, () => {}, 'u24-x86_64', '').done;
    await downloadFirmware(rel, () => {}, undefined, 'abc').done;
    expect(urls().some((u) => u.includes('option-'))).toBe(false);
  });
});

describe('savedToSend — 받아 둔 것을 보낼 때도 받은 직후처럼 후보를 다 넘긴다', () => {
  const files = [ZIP, TAR, CORE22, CORE24].map((name) => ({ name, size: 1 }));
  const alts = (system: string | null) => savedToSend(files, pickPackage(files, rel, system)!, system).alts?.map((x) => x.name);
  it('구형 로봇: zip 을 못 받는 로봇에 전체 타르볼이 갈 수 있다', () => { expect(alts(LEGACY_SYSTEM)).toContain(TAR); });
  it('시스템을 모르면 나머지 시스템의 core 도 후보다', () => { expect(alts(null)).toContain(CORE24); });
  it('시스템을 알면 후보는 없다 — 이름이 정해져야 설치표로 보낸다', () => { expect(alts('u24-x86_64')).toBeUndefined(); });
});

describe('groupSaved — 받아 둔 파일은 목록에 없는 판이어도 줄로 남는다', () => {
  const nightly: FwRelease = { tag: 'v1.2612.0-nightly.bbbb2222', version: '1.2612.0-nightly.bbbb2222', publishedAt: '2026-12-22', latest: true, channel: 'nightly',
    core: ['core-v1.2612.0-1222-u22-x86_64.rbq', 'core-v1.2612.0-1222-u24-x86_64.rbq'] };
  const release = (tag: string): FwRelease => ({ tag, version: tag.slice(1), publishedAt: '', latest: false, channel: 'release' });
  const f = (name: string, id?: string) => ({ name, size: 300 << 20, id });
  const shape = (files: ReturnType<typeof f>[], rels: FwRelease[]) =>
    groupSaved(files, rels).map((g) => ({ rel: g.rel?.tag, label: g.label, names: g.files.map((x) => x.name) }));

  it('어제 나이틀리는 오늘 줄에 섞이지 않고 제 줄이 된다', () => {
    const today = f('core-v1.2612.0-1222-u22-x86_64.rbq', nightly.tag);
    const old22 = f('core-v1.2612.0-1221-u22-x86_64.rbq', 'v1.2612.0-nightly.aaaa1111');
    const old24 = f('core-v1.2612.0-1221-u24-x86_64.rbq', 'v1.2612.0-nightly.aaaa1111');
    expect(shape([old22, today, old24], [nightly])).toEqual([
      { rel: undefined, label: 'v1.2612.0-1221', names: [old22.name, old24.name] },
      { rel: nightly.tag, label: 'v1.2612.0-1222', names: [today.name] },
    ]);
  });

  it('같은 판의 core 와 구형용 RBQ-* 는 한 줄에 모인다 — 한쪽이 묻히면 [제거]가 남긴다', () => {
    expect(shape([f('RBQ-nightly.zip', nightly.tag), f('core-v1.2612.0-1222-u22-x86_64.rbq', nightly.tag)], [nightly])).toEqual([
      { rel: nightly.tag, label: 'nightly', names: ['RBQ-nightly.zip', 'core-v1.2612.0-1222-u22-x86_64.rbq'] }]);
  });

  it('이름이 고정인 옛 나이틀리(RBQ-nightly.zip)는 표식이 없거나 다르면 오늘 줄에 붙지 않는다', () => {
    expect(shape([f('RBQ-nightly.zip')], [nightly])).toEqual([{ rel: undefined, label: 'nightly', names: ['RBQ-nightly.zip'] }]);
    expect(shape([f('RBQ-nightly.zip', 'v1.2612.0-nightly.aaaa1111')], [nightly])[0].rel).toBeUndefined();
  });

  it('목록에서 빠진 판도 표식으로 묶는다 — 이름이 같은 다른 빌드가 한 줄에서 대신 나가지 않게', () => {
    const [a, b] = ['v1.2612.0-nightly.aaaa1111', 'v1.2612.0-nightly.cccc3333'];
    const rows = groupSaved([f('RBQ-nightly.zip', b), f('RBQ-nightly.tar.gz', a), f('core-v1.2612.0-1221-u22-x86_64.rbq', a)], [nightly]);
    expect(rows.map((g) => g.files.map((x) => x.name))).toEqual([['RBQ-nightly.zip'], ['RBQ-nightly.tar.gz', 'core-v1.2612.0-1221-u22-x86_64.rbq']]);
    expect(new Set(rows.map((g) => g.key)).size).toBe(2);
  });

  it('표식 없는 정식 파일은 이름의 태그가 같은 판에만 붙는다 — [제거]가 다른 판 파일을 지우지 않게', () => {
    expect(shape([f('RBQ-v1.2611.0.zip'), f('core-v1.2612.0-u22-x86_64.rbq')], [release('v1.2612.0'), release('v1.2611.0')])).toEqual([
      { rel: 'v1.2611.0', label: 'v1.2611.0', names: ['RBQ-v1.2611.0.zip'] },
      { rel: 'v1.2612.0', label: 'v1.2612.0', names: ['core-v1.2612.0-u22-x86_64.rbq'] },
    ]);
  });

  it('목록을 못 받은 때(로봇 망)에도 받아 둔 것은 나온다', () => {
    expect(shape([f('core-v1.2612.0-u22-x86_64.rbq', 'v1.2612.0')], [])).toEqual([
      { rel: undefined, label: 'v1.2612.0', names: ['core-v1.2612.0-u22-x86_64.rbq'] }]);
  });
});

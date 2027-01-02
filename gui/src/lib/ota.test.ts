import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

vi.hoisted(() => { process.env.EXPO_PUBLIC_ROBOT_OTA_TOKEN = 'tok'; });
const robot = vi.hoisted(() => ({
  part: 0,
  total: 0,
  down: false,
  dropAt: 0,
  dropOnApply: false,
  dropAtEnd: false,
  watcher: null as null | { reply: (m: object) => void },
  stage: 'idle' as 'idle' | 'receiving' | 'deploying',
  last: null as null | { ok: boolean; fileName: string; message?: string; at: number },
  starts: [] as number[],
  bytes: 0,
  option: '',
  removeAsks: [] as object[],
  urls: [] as string[],
  auths: [] as string[],
  opened: [] as { uri: string; range?: { offset: number; length: number } }[],
  legacy: false,
  release: null as null | (() => void),
  legacySock: null as null | { close: () => void },
  serial: 'A',
  serialDown: false,
  swapOnDrop: false,
}));

vi.mock('./robotTunnel', () => ({
  viaRemote: () => false, tunnelReady: () => true, TunnelWebSocket: class {}, RemoteUnsupportedError: class extends Error {},
}));
vi.mock('./demoFlag', () => ({ isDemo: () => false }));
vi.mock('@/lib/i18n', () => ({ t: (k: string) => k }));
vi.mock('./firmwareRelease', () => ({
  coreSystemOf: (n: string) => /-(u\d\d-\w+)\.rbq$/.exec(n)?.[1] ?? null,
  fileSidecars: async () => ({ sha256: 'ab'.repeat(32) }),
}));
vi.mock('./fileStream', () => ({
  openFileStream: (uri: string, range?: { offset: number; length: number }) => {
    robot.opened.push({ uri, range });
    let done = false;
    return {
      read: async () => (done ? { done: true, value: undefined } : (done = true, { done: false, value: new Uint8Array(robot.total) })),
      cancel: async () => {},
    };
  },
}));

vi.mock('./rest', () => ({
  rest: {
    serialNumber: async () => { if (robot.serialDown) throw new Error('HTTP 0'); return { serial_number: robot.serial }; },
    optionTicket: async () => { throw new Error('HTTP 404'); },
  },
}));
vi.mock('./robotGuard', () => ({ robotGuard: () => ({ expected: () => null }) }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: '192.168.0.10' }) } }));

class FakeWS {
  onmessage: ((e: { data: string }) => void) | null = null;
  onerror: (() => void) | null = null;
  onclose: (() => void) | null = null;
  binaryType = '';
  private open = true;
  constructor(url: string) {
    robot.urls.push(url);
    queueMicrotask(() => {
      if (robot.down) { this.shut(); return; }
      if (robot.legacy) { this.reply({ type: 'connected', protocol: 1 }); return; }
      const busy = robot.stage === 'idle' ? undefined : { stage: robot.stage, fileName: NAME };
      if (robot.stage === 'deploying') robot.watcher = this;
      this.reply({ type: 'connected', protocol: 2, system: 'u22-x86_64', ...(busy ? { busy } : {}), ...(robot.last ? { last: robot.last } : {}) });
    });
  }
  reply(m: object) { if (this.open) queueMicrotask(() => this.open && this.onmessage?.({ data: JSON.stringify(m) })); }
  private shut() {
    if (!this.open) return;
    this.open = false;
    if (robot.swapOnDrop) Object.assign(robot, { swapOnDrop: false, serial: 'B', part: 0, stage: 'idle', starts: [], bytes: 0 });
    queueMicrotask(() => this.onclose?.());
  }
  send(d: string | ArrayBuffer) {
    if (!this.open) return;
    if (typeof d === 'string') {
      const m = JSON.parse(d);
      if (m.type === 'start_transfer') robot.auths.push(m.auth);
      if (m.type === 'start_transfer' && robot.legacy) { robot.part = 0; robot.starts.push(0); this.reply({ type: 'ready' }); return; }
      if (m.type === 'start_transfer') { robot.stage = 'receiving'; robot.starts.push(robot.part); this.reply({ type: 'ready', resumeFrom: robot.part }); }
      if (m.type === 'remove_option') {
        robot.removeAsks.push(m);
        this.reply(robot.option ? { type: 'option_removed', name: robot.option } : { type: 'error', message: 'No option is installed' });
        robot.option = '';
      }
      return;
    }
    robot.part += d.byteLength;
    robot.bytes += d.byteLength;
    if (robot.legacy && robot.part === robot.total) {
      robot.legacySock = this;
      robot.release = () => { this.reply({ type: 'progress', received: robot.part, percentage: 100 }); this.reply({ type: 'complete' }); };
      return;
    }
    this.reply({ type: 'progress', received: robot.part, percentage: Math.floor((robot.part * 100) / robot.total) });
    if (robot.dropAt && robot.part >= robot.dropAt) { robot.dropAt = 0; robot.stage = 'idle'; this.shut(); return; }
    if (robot.part === robot.total) {
      robot.stage = 'deploying';
      if (robot.dropAtEnd) { robot.dropAtEnd = false; this.shut(); return; }
      this.reply({ type: 'complete' });
      this.reply({ type: 'applying', step: 'deploy' });
      if (robot.dropOnApply) { robot.dropOnApply = false; queueMicrotask(() => queueMicrotask(() => this.shut())); return; }
      robot.stage = 'idle';
      this.reply({ type: 'deployed' });
    }
  }
  close() { this.shut(); }
}

const NAME = 'core-v1.2609.0-1019-u22-x86_64.rbq';
const file = () => ({ uri: 'file:///pkg', name: NAME, size: robot.total });

import { coreErrorText, otaTransfer, otaRemoveOption, type OtaProgress } from './ota';
import { otaSend } from './otaTicket';

beforeEach(() => {
  Object.assign(robot, { part: 0, total: 5 * 64 * 1024, down: false, dropAt: 0, dropOnApply: false, stage: 'idle', last: null, starts: [], bytes: 0, option: '', removeAsks: [], urls: [], auths: [], opened: [], legacy: false, release: null, legacySock: null, serial: 'A', serialDown: false, swapOnDrop: false });
  vi.stubGlobal('WebSocket', FakeWS);
  vi.useFakeTimers({ toFake: ['setTimeout', 'clearTimeout', 'Date'] });
});
afterEach(() => { vi.useRealTimers(); vi.unstubAllGlobals(); });

async function settle(p: Promise<void>) {
  let out: unknown = 'pending';
  p.then(() => { out = 'ok'; }, (e) => { out = e; });
  for (let i = 0; i < 200 && out === 'pending'; i++) await vi.advanceTimersByTimeAsync(1000);
  return out;
}

describe('otaTransfer — 끊김', () => {
  it('전송 중 끊기면 다시 붙어 받은 데부터 이어 보낸다(같은 바이트를 두 번 보내지 않는다)', async () => {
    robot.dropAt = 2 * 64 * 1024;
    const phases: OtaProgress['phase'][] = [];
    const h = otaTransfer('10.0.0.1', file(), (p) => phases.push(p.phase));
    expect(await settle(h.done)).toBe('ok');
    expect(robot.starts).toEqual([0, 2 * 64 * 1024]);
    expect(robot.bytes).toBe(robot.total);
    expect(phases).toContain('reconnecting');
    expect(phases.at(-1)).toBe('complete');
  });

  it('설치 중 끊기면 다시 붙어 결과를 묻는다 — 아직 설치 중이면 기다리고, 끝났으면 last 로 판정', async () => {
    robot.dropOnApply = true;
    const phases: OtaProgress['phase'][] = [];
    const h = otaTransfer('10.0.0.1', file(), (p) => phases.push(p.phase));
    const out = settle(h.done);
    await vi.advanceTimersByTimeAsync(6000);
    expect(robot.watcher).not.toBeNull();
    expect(phases.at(-1)).toBe('applying');
    robot.stage = 'idle';
    robot.watcher!.reply({ type: 'deployed' });
    expect(await out).toBe('ok');
    expect(robot.bytes).toBe(robot.total);
  });

  it('설치가 실패했다고 남아 있으면 그 사유로 실패', async () => {
    robot.dropOnApply = true;
    const h = otaTransfer('10.0.0.1', file(), () => {});
    const out = settle(h.done);
    await vi.advanceTimersByTimeAsync(10);
    robot.stage = 'idle';
    robot.last = { ok: false, fileName: NAME, message: 'deploy.bash failed — the previous version was restored', at: Date.now() / 1000 };
    const e = await out;
    expect(String(e)).toMatch('previous version was restored');
  });

  it('다 보낸 직후(complete 전) 끊겼는데 로봇이 이미 끝냈으면 다시 보내지 않고 결과로 끝낸다', async () => {
    robot.dropAtEnd = true;
    const h = otaTransfer('10.0.0.1', file(), () => {});
    const out = settle(h.done);
    await vi.advanceTimersByTimeAsync(10);
    robot.stage = 'idle';
    robot.last = { ok: true, fileName: NAME, at: Date.now() / 1000 };
    expect(await out).toBe('ok');
    expect(robot.bytes).toBe(robot.total);
  });

  it('한 번도 못 붙으면 오래 매달리지 않고 대상이 없다고 알린다', async () => {
    robot.down = true;
    const h = otaTransfer('10.0.0.1', file(), () => {});
    const e = await settle(h.done);
    expect(String(e)).toMatch('연결 실패');
  });
});

describe('otaSend — 보내는 도중 같은 주소에 다른 로봇이 답한다(AP 로봇은 모두 192.168.0.10)', () => {
  it('전송 중 끊긴 뒤 다른 로봇이 답하면 한 바이트도 보내지 않고 멈춘다', async () => {
    Object.assign(robot, { dropAt: 2 * 64 * 1024, swapOnDrop: true });
    expect(String(await settle(otaSend('192.168.0.10', file(), () => {}).done))).toMatch('다른 로봇');
    expect(robot).toMatchObject({ serial: 'B', starts: [], bytes: 0 });
  });

  it('설치 결과를 물으러 다시 붙은 곳이 다른 로봇이면 그 로봇의 지난 결과를 성공으로 읽지 않는다', async () => {
    Object.assign(robot, { dropOnApply: true, swapOnDrop: true });
    const out = settle(otaSend('192.168.0.10', file(), () => {}).done);
    await vi.advanceTimersByTimeAsync(10);
    robot.last = { ok: true, fileName: NAME, at: Date.now() / 1000 };
    expect(String(await out)).toMatch('다른 로봇');
  });

  it('다시 붙었는데 시리얼을 못 읽으면 보내지 않고 다시 붙어 보다가, 읽히면 이어 보낸다', async () => {
    robot.dropAt = 2 * 64 * 1024;
    const out = settle(otaSend('192.168.0.10', file(), () => {}).done);
    await vi.advanceTimersByTimeAsync(10);
    robot.serialDown = true;
    await vi.advanceTimersByTimeAsync(5000);
    expect(robot.starts).toEqual([0]);
    robot.serialDown = false;
    expect(await out).toBe('ok');
    expect(robot.starts).toEqual([0, 2 * 64 * 1024]);
  });

  it('처음부터 시리얼을 안 주는 로봇에는 종전대로 보낸다', async () => {
    Object.assign(robot, { serialDown: true, dropAt: 2 * 64 * 1024 });
    expect(await settle(otaSend('192.168.0.10', file(), () => {}).done)).toBe('ok');
    expect(robot.bytes).toBe(robot.total);
  });
});

describe('otaTransfer — 로봇 시계가 앱과 다르다(인터넷 없는 AP 현장)', () => {
  it('시계가 늦은 로봇이 이미 설치를 끝냈으면 다시 보내지 않는다', async () => {
    robot.dropAtEnd = true;
    const out = settle(otaTransfer('10.0.0.1', file(), () => {}).done);
    await vi.advanceTimersByTimeAsync(10);
    robot.stage = 'idle';
    robot.last = { ok: true, fileName: NAME, at: Date.now() / 1000 - 300 };
    expect(await out).toBe('ok');
    expect(robot.bytes).toBe(robot.total);
  });

  it('시계가 빠른 로봇에 남은 지난번 같은 파일의 결과를 이번 것으로 읽지 않는다', async () => {
    robot.last = { ok: false, fileName: NAME, message: 'old failure', at: Date.now() / 1000 + 300 };
    robot.dropAt = 2 * 64 * 1024;
    expect(await settle(otaTransfer('10.0.0.1', file(), () => {}).done)).toBe('ok');
    expect(robot.starts).toEqual([0, 2 * 64 * 1024]);
  });
});

describe('otaTransfer — 구형 로봇(프로토콜 1)', () => {
  const OLD = { uri: 'file:///pkg', name: 'RBQ-1.99.0.tar.gz', size: 0 };
  it('다 보낸 뒤 설치하느라 몇 분 조용해도 끊지 않고 complete 를 기다린다(다시 보내지 않는다)', async () => {
    robot.legacy = true;
    const phases: OtaProgress['phase'][] = [];
    const h = otaTransfer('10.0.0.1', { ...OLD, size: robot.total }, (p) => phases.push(p.phase));
    const out = settle(h.done);
    await vi.advanceTimersByTimeAsync(5 * 60_000);
    expect(robot.release).not.toBeNull();
    expect(phases.at(-1)).toBe('applying');
    expect(phases).not.toContain('reconnecting');
    robot.release!();
    expect(await out).toBe('ok');
    expect(robot.starts).toEqual([0]);
    expect(robot.bytes).toBe(robot.total);
  });

  it('설치 중 끊기면 다시 보내지 않고 버전을 확인하라고 끝낸다', async () => {
    robot.legacy = true;
    const h = otaTransfer('10.0.0.1', { ...OLD, size: robot.total }, () => {});
    const out = settle(h.done);
    await vi.advanceTimersByTimeAsync(40_000);
    robot.legacySock!.close();
    expect(String(await out)).toMatch('로봇 버전을 확인하세요');
    expect(robot.starts).toEqual([0]);
    expect(robot.bytes).toBe(robot.total);
  });
});

describe('otaTransfer — 파일 안의 한 범위(USB 묶음 항목)', () => {
  it('range 가 있으면 그 범위로 리더를 열고, 크기는 그 길이다', async () => {
    const range = { offset: 4096, length: robot.total };
    const h = otaTransfer('10.0.0.1', { uri: 'file:///bundle.tar', name: NAME, size: robot.total, range }, () => {});
    expect(await settle(h.done)).toBe('ok');
    expect(robot.opened).toEqual([{ uri: 'file:///bundle.tar', range }]);
    expect(robot.bytes).toBe(robot.total);
  });
});

describe('otaRemoveOption — 옵션 지우기(같은 소켓의 remove_option)', () => {
  it('핸드셰이크 뒤 remove_option 을 보내고, 로봇이 지운 옵션 이름으로 끝난다', async () => {
    robot.option = 'abc';
    expect(await settle(otaRemoveOption('10.0.0.1').then((r) => { expect(r).toEqual({ name: 'abc' }); }))).toBe('ok');
    expect(robot.removeAsks).toEqual([{ type: 'remove_option', auth: expect.any(String) }]);
    expect(robot.option).toBe('');
  });
  it('로봇이 거부하면 그 사유로 실패한다', async () => {
    expect(String(await settle(otaRemoveOption('10.0.0.1').then(() => {})))).toMatch('No option is installed');
  });
  it('못 붙으면 실패한다', async () => {
    robot.down = true;
    expect(String(await settle(otaRemoveOption('10.0.0.1').then(() => {})))).toMatch('연결 실패');
  });
});

describe('otaTransfer — 설치표', () => {
  it('설치표를 주면 start_transfer 는 표로, 핸드셰이크는 공용 열쇠로(끝난 뒤 다시 붙어도 마지막 결과를 받게)', async () => {
    expect(await settle(otaTransfer('10.0.0.1', file(), () => {}, [], 'tk-1').done)).toBe('ok');
    expect(robot.auths).toEqual(['tk-1']);
    expect(robot.urls[0]).toContain('auth=tok');
  });
});

it('서 있는 로봇이 거절하면 한국어로, 그 밖은 로봇 문구 그대로', () => {
  expect(coreErrorText('The robot is not sitting — sit it down, then try again')).toBe('로봇이 앉아 있을 때만 설치할 수 있습니다 — 로봇을 앉힌 뒤 다시 하세요');
  expect(coreErrorText('The robot is not sitting — the legs hold the body up, use Position Sit first')).toBe('다리가 몸을 받치고 있어 설치할 수 없습니다 — [Position Sit] 으로 앉힌 뒤 다시 하세요');
  expect(coreErrorText('deploy.bash failed (exit 3)')).toBe('deploy.bash failed (exit 3)');
});

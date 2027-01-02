import { describe, it, expect, vi, beforeEach } from 'vitest';
const calls: { target: number; cmd: number; para: unknown }[] = [];
let fail: unknown = null;
vi.mock('./rest', () => ({
  rest: {
    commandStruct: (_ip: string, target: number, cmd: number, para: unknown) => {
      calls.push({ target, cmd, para });
      const e = fail; fail = null;
      return e ? Promise.reject(e) : Promise.resolve({});
    },
  },
}));
import { sendUserCommand } from './userCommand';
import { useStandGate } from './standGate';

const gate409 = Object.assign(new Error('HTTP 409'), { status: 409, detail: JSON.stringify({ error: 'equipment_without_payload', ids: ['0x150'] }) });
const flush = () => new Promise((r) => setTimeout(r, 0));

describe('USER_COMMAND stand gate — [Auto Recovery] 처럼 user_command 로 일으키는 명령도 창을 띄운다', () => {
  beforeEach(() => { calls.length = 0; fail = null; useStandGate.setState({ pending: null }); vi.spyOn(console, 'warn').mockImplementation(() => {}); });

  it('409 stand gate 면 확인 창 — [그래도 세우기]는 같은 명령을 force 로 한 번만', async () => {
    fail = gate409;
    sendUserCommand(1, 2);
    await flush();
    const p = useStandGate.getState().pending;
    expect(p?.reason).toBe('equipment_without_payload');
    p!.force();
    await flush();
    expect(calls).toEqual([{ target: 1, cmd: 2, para: {} }, { target: 1, cmd: 2, para: { force: true } }]);
  });

  it('force 로 보낸 것이 또 거절되면 창을 다시 띄우지 않는다', async () => {
    fail = gate409;
    sendUserCommand(1, 2);
    await flush();
    const p = useStandGate.getState().pending!;
    useStandGate.setState({ pending: null });
    fail = gate409;
    p.force();
    await flush();
    expect(useStandGate.getState().pending).toBeNull();
  });

  it('다른 실패(403 등)는 창 없이 경고만', async () => {
    fail = Object.assign(new Error('HTTP 403'), { status: 403, detail: '{"error":"not owner"}' });
    sendUserCommand(1, 2);
    await flush();
    expect(useStandGate.getState().pending).toBeNull();
    expect(console.warn).toHaveBeenCalled();
  });
});

describe('로봇이 거절한 까닭은 누른 자리로 돌아간다 — 화면이 알릴 수 있게', () => {
  const no = Object.assign(new Error('/api/motion/command → 403 (not owner)'), { status: 403 });
  beforeEach(() => { calls.length = 0; fail = null; useStandGate.setState({ pending: null }); vi.spyOn(console, 'warn').mockImplementation(() => {}); });

  it('받으면 끝나고, 거절하면 로봇이 준 까닭으로 실패한다', async () => {
    await expect(sendUserCommand(1, 2)).resolves.not.toThrow();
    fail = no;
    await expect(sendUserCommand(1, 2)).rejects.toThrow('403 (not owner)');
  });

  it('취소한 명령은 실패가 아니다', async () => {
    const stop = new AbortController();
    stop.abort();
    fail = new Error('aborted');
    await expect(sendUserCommand(1, 2, [], [], [], { signal: stop.signal })).resolves.toBeUndefined();
  });

  it('기립 거절은 확인 창이 말한다 — [그래도 세우기]로 다시 보낸 것까지 거절되면 그 까닭이 누른 자리로 간다', async () => {
    fail = gate409;
    const told = vi.fn();
    sendUserCommand(1, 2).catch(told);
    await flush();
    expect(told).not.toHaveBeenCalled();
    fail = no;
    useStandGate.getState().pending!.force();
    await flush();
    expect(told).toHaveBeenCalledWith(no);
  });

  it('답을 보지 않는 자리(누르는 동안 되풀이·저절로)는 종전대로 콘솔에만 남는다', async () => {
    const stray = vi.fn();
    process.on('unhandledRejection', stray);
    fail = no;
    sendUserCommand(1, 2);
    await flush();
    await flush();
    process.off('unhandledRejection', stray);
    expect(console.warn).toHaveBeenCalled();
    expect(stray).not.toHaveBeenCalled();
  });
});

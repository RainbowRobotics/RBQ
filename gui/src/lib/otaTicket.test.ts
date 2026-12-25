import { beforeEach, describe, expect, it, vi } from 'vitest';

const s = vi.hoisted(() => ({
  ticket: null as null | string | Error,
  asks: [] as object[],
  sends: [] as (string | undefined)[],
  removes: [] as (string | undefined)[],
  fail: [] as (Error | null)[],
}));

vi.mock('./demoFlag', () => ({ isDemo: () => false }));
vi.mock('./robotTunnel', () => ({ viaRemote: () => false }));
vi.mock('@/store/robot', () => ({ useRobot: { getState: () => ({ ip: 'ip' }) } }));
vi.mock('./rest', () => ({
  rest: {
    serialNumber: async () => ({ serial_number: 'A' }),
    optionTicket: async (_ip: string, what: object) => {
      s.asks.push(what);
      if (s.ticket instanceof Error) throw s.ticket;
      return { ticket: s.ticket, expiresIn: 600 };
    },
  },
}));
vi.mock('./ota', () => ({
  otaTransfer: (_ip: string, _f: object, _p: unknown, _alts: unknown, auth?: string) => {
    s.sends.push(auth);
    const r = s.fail.shift() ?? null;
    return { cancel: () => {}, done: r ? Promise.reject(r) : Promise.resolve() };
  },
  otaRemoveOption: async (_ip: string, _t?: number, auth?: string) => {
    s.removes.push(auth);
    const r = s.fail.shift() ?? null;
    if (r) throw r;
    return { name: 'option-x' };
  },
}));

import { otaRemove, otaSend } from './otaTicket';

const F = { uri: 'file:///p', name: 'option-demo-v1.rbo', size: 10 };
const REJECT = new Error('OTA authentication failed — the install ticket is wrong or expired; ask the robot for a new one');

beforeEach(() => Object.assign(s, { ticket: 'tk', asks: [], sends: [], removes: [], fail: [] }));

describe('otaSend', () => {
  it('표를 받으면 그 파일 이름으로 받아 표로 보낸다', async () => {
    await otaSend('ip', F, () => {}).done;
    expect(s.asks).toEqual([{ fileName: F.name }]);
    expect(s.sends).toEqual(['tk']);
  });

  it('표를 못 받으면(옛 본체·평문·2PC) 지금처럼 열쇠로', async () => {
    s.ticket = new Error('/api/option/ticket → HTTP 404');
    await otaSend('ip', F, () => {}).done;
    expect(s.sends).toEqual([undefined]);
  });

  it('로봇이 표를 거절하면 열쇠로 한 번 더', async () => {
    s.fail = [REJECT, null];
    await otaSend('ip', F, () => {}).done;
    expect(s.sends).toEqual(['tk', undefined]);
  });

  it('표와 상관없는 실패는 그대로 알린다(열쇠로 다시 보내지 않는다)', async () => {
    s.fail = [new Error('Package signature check failed')];
    await expect(otaSend('ip', F, () => {}).done).rejects.toThrow('signature');
    expect(s.sends).toEqual(['tk']);
  });

  it('후보가 여럿이면(보낼 이름을 미리 모름) 표 없이 열쇠로', async () => {
    await otaSend('ip', F, () => {}, [{ ...F, name: 'core-x-u24-x86_64.rbq' }]).done;
    expect(s.asks).toEqual([]);
    expect(s.sends).toEqual([undefined]);
  });
});

describe('otaRemove', () => {
  it('지우기 표로, 거절되면 열쇠로 한 번 더', async () => {
    s.fail = [new Error('OTA authentication failed — ask the robot for a new option ticket, or update the GUI'), null];
    expect(await otaRemove('ip')).toEqual({ name: 'option-x' });
    expect(s.asks).toEqual([{ remove: true }]);
    expect(s.removes).toEqual(['tk', undefined]);
  });
});

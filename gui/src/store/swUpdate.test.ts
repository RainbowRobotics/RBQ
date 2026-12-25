import { describe, it, expect, beforeEach, vi } from 'vitest';
vi.mock('./robot', async () => ({ useRobot: (await import('zustand')).create(() => ({ ip: '192.168.0.10' })) }));
vi.mock('./robots', async () => ({ SIM_SERIAL: 'sim', useRobots: (await import('zustand')).create(() => ({ currentSerial: 'a' as string | null })) }));
vi.mock('@/lib/fileStream', () => ({ discardPicked: vi.fn() }));
import { useRobot } from './robot';
import { useRobots } from './robots';
import { robotSeq } from './robotSwitch';
import { discardPicked } from '@/lib/fileStream';
import { useSwJobs, applyOtaPcs, knownPcs, motionOnly, pickRow, swBanner, pkgVersion, stillOn, swRefs } from './swUpdate';

const S = () => useSwJobs.getState();
const set = (p: Partial<ReturnType<typeof S>>) => useSwJobs.setState(p);
const FILE = { uri: 'x', name: 'core-v1.2611.0-u22-x86_64.rbq', size: 300 << 20 };

describe('swUpdate — 화면 밖에서 이어지는 업데이트', () => {
  beforeEach(() => useSwJobs.setState({
    open: 0, unseen: null, prog: null, sendingOpt: false, err: null, doneMsg: false,
    dlTag: null, rowDl: false, dlProg: null, rowProg: null, appBusy: false, appMsg: null, appErr: null, file: FILE,
  }));

  it('패널이 떠 있으면 배너가 없다', () => {
    set({ open: 1, prog: { phase: 'transfer', percentage: 40, acked: 1, total: 2 } });
    expect(swBanner(S())).toBeNull();
  });

  it('보내는 중 % 와 설치 중을 알린다', () => {
    set({ prog: { phase: 'transfer', percentage: 57, acked: 1, total: 2 } });
    expect(swBanner(S())).toMatchObject({ tone: 'run', closable: false });
    expect(swBanner(S())!.text).toContain('v1.2611.0');
    expect(swBanner(S())!.text).toContain('57%');
    set({ prog: { phase: 'applying', percentage: 100, acked: 2, total: 2 } });
    expect(swBanner(S())!.text).toContain('설치하는 중');
  });

  it('패널 밖에서 전송이 끝나면 결과를 한 번 알린다 — 성공·실패', () => {
    set({ prog: { phase: 'applying', percentage: 100, acked: 2, total: 2 } });
    set({ prog: { phase: 'complete', percentage: 100, acked: 2, total: 2 }, doneMsg: true });
    expect(S().unseen).toBe('send');
    expect(swBanner(S())).toMatchObject({ tone: 'ok', closable: true });
    set({ unseen: null });
    expect(swBanner(S())).toBeNull();

    set({ prog: { phase: 'transfer', percentage: 10, acked: 1, total: 2 }, doneMsg: false });
    set({ prog: null, err: 'deploy failed' });
    expect(swBanner(S())).toMatchObject({ tone: 'bad' });
    expect(swBanner(S())!.text).toContain('deploy failed');
  });

  it('패널이 떠 있는 동안 끝난 일은 배너로 다시 알리지 않는다', () => {
    set({ open: 1, prog: { phase: 'transfer', percentage: 10, acked: 1, total: 2 } });
    set({ prog: { phase: 'complete', percentage: 100, acked: 2, total: 2 }, doneMsg: true });
    set({ open: 0 });
    expect(S().unseen).toBeNull();
    expect(swBanner(S())).toBeNull();
  });

  it('옵션 먼저 보낸 뒤 본체로 넘어가는 순간에도 결과로 오인하지 않는다', () => {
    set({ sendingOpt: true, prog: { phase: 'transfer', percentage: 90, acked: 1, total: 2 } });
    set({ sendingOpt: false, prog: null });
    set({ prog: { phase: 'connecting', percentage: 0, acked: 0, total: 2 } });
    expect(swBanner(S())).toMatchObject({ tone: 'run' });
  });

  it('받기가 끝나면 로봇에 보내라고 알린다', () => {
    set({ dlTag: 'v1.2611.0', dlProg: { written: 100 << 20, total: 300 << 20 } });
    expect(swBanner(S())!.text).toContain('100 MB / 300 MB');
    set({ dlTag: null, dlProg: null });
    expect(swBanner(S())).toMatchObject({ tone: 'ok' });
    expect(swBanner(S())!.text).toContain('로봇에 보내세요');
  });

  it('패키지 이름에서 버전을 읽는다', () => {
    expect(pkgVersion('core-v1.2611.0-1102-u22-x86_64.rbq')).toBe('v1.2611.0-1102');
    expect(pkgVersion('RBQ-v1.19.1.tar.gz')).toBe('v1.19.1');
    expect(pkgVersion('notes.txt')).toBeUndefined();
  });
});

describe('swUpdate — 로봇을 바꾸면 지난 로봇의 결과를 지운다', () => {
  beforeEach(() => {
    useRobot.setState({ ip: '192.168.0.10' });
    useRobots.setState({ currentSerial: 'a' });
    useSwJobs.setState({ open: 0, prog: null, sendingOpt: false, dlTag: null, rowDl: false,
      askReboot: true, doneMsg: true, unseen: 'send', err: null, file: FILE, sigFor: FILE.uri });
  });

  it('끝난 전송의 재부팅 질문·결과·고른 파일이 새 로봇으로 넘어가지 않는다', () => {
    useRobot.setState({ ip: '192.168.0.11' });
    expect(S()).toMatchObject({ askReboot: false, doneMsg: false, unseen: null, file: null, sigFor: null });
  });

  it('주소가 같아도 다른 로봇을 고르면 지운다 — 재부팅 질문이 새 로봇을 겨누지 않게', () => {
    useRobots.setState({ currentSerial: 'b' });
    expect(S()).toMatchObject({ askReboot: false, doneMsg: false, unseen: null, file: null, sigFor: null });
  });

  it('앱 내 시뮬에 다녀오거나 임시 줄이 시리얼을 찾은 것은 같은 로봇이다 — 시뮬을 거쳐 다른 로봇을 고르면 지운다', () => {
    useRobots.setState({ currentSerial: 'sim' });
    useRobots.setState({ currentSerial: 'a' });
    expect(S().askReboot).toBe(true);
    useRobots.setState({ currentSerial: 'pending:10.0.0.5' });
    set({ askReboot: true });
    useRobots.setState({ currentSerial: 'c' });
    expect(S().askReboot).toBe(true);
    useRobots.setState({ currentSerial: 'sim' });
    useRobots.setState({ currentSerial: 'b' });
    expect(S().askReboot).toBe(false);
  });

  it('같은 주소로 다시 붙으면 그대로 둔다', () => {
    useRobot.setState({ ip: '192.168.0.10' });
    expect(S()).toMatchObject({ askReboot: true, doneMsg: true, unseen: 'send' });
  });

  it('보내는 중이면 건드리지 않는다 — 전송은 처음 고른 로봇으로 계속 간다', () => {
    set({ prog: { phase: 'transfer', percentage: 40, acked: 1, total: 2 } });
    useRobot.setState({ ip: '192.168.0.11' });
    expect(S().file).toEqual(FILE);
  });
});

describe('swUpdate — 보내는 도중 로봇을 바꾸면 끝나도 재부팅을 묻지 않는다', () => {
  it('보내기 시작한 로봇에 아직 붙어 있을 때만 참', () => {
    useRobot.setState({ ip: '192.168.0.10' });
    useRobots.setState({ currentSerial: 'a' });
    const seq = robotSeq();
    expect(stillOn('192.168.0.10', seq)).toBe(true);
    useRobot.setState({ ip: '192.168.0.11' });
    expect(stillOn('192.168.0.10', seq)).toBe(false);
    useRobot.setState({ ip: '192.168.0.10' });
    useRobots.setState({ currentSerial: 'b' });
    expect(stillOn('192.168.0.10', seq)).toBe(false);
  });
});

describe('swUpdate — 고른 파일의 앱 캐시 복사본', () => {
  const gone = () => vi.mocked(discardPicked).mock.calls.map((c) => c[0]);
  beforeEach(() => {
    useSwJobs.setState({ prog: null, sendingOpt: false, file: { uri: 'a', name: 'core-a.rbq', size: 1 } });
    swRefs.handle.current = null;
    vi.mocked(discardPicked).mockClear();
  });

  it('다른 파일로 바뀌거나 비면 앞 파일을 지운다 — 서명만 붙인 같은 파일은 둔다', () => {
    set({ file: { uri: 'a', name: 'core-a.rbq', size: 1, sidecars: { signature: 's' } } });
    expect(gone()).toEqual([]);
    set({ file: { uri: 'b', name: 'core-b.rbq', size: 1 } });
    expect(gone()).toEqual(['a']);
    set({ file: null });
    expect(gone()).toEqual(['a', 'b']);
  });

  it('보내는 중에 바뀌면 그 전송이 끝난 뒤에 지운다', () => {
    swRefs.handle.current = {} as never;
    set({ prog: { phase: 'transfer', percentage: 10, acked: 0, total: 2 } });
    set({ file: { uri: 'b', name: 'core-b.rbq', size: 1 } });
    expect(gone()).toEqual([]);
    set({ prog: { phase: 'complete', percentage: 100, acked: 2, total: 2 } });
    expect(gone()).toEqual([]);
    swRefs.handle.current = null;
    set({ prog: null });
    expect(gone()).toEqual(['a']);
  });
});

describe('applyOtaPcs — 대상 PC 자동 선택', () => {
  beforeEach(() => set({ tgt: 'motion', pcs: null, prog: null, sendingOpt: false, askReboot: false }));

  it('Motion 만 답하면 Motion 이 대상이다', () => {
    set({ tgt: 'vision' });
    applyOtaPcs('a', true, false);
    expect(S().tgt).toBe('motion');
  });

  it('비전만 답해도 대상을 비전으로 바꾸지 않는다 — Motion 이 한 번 못 답한 것이다. 고르는 버튼은 남는다', () => {
    applyOtaPcs('a', false, true);
    expect(S().tgt).toBe('motion');
    expect(knownPcs(S().pcs, true)).toEqual({ motion: true, vision: true });
  });

  it('둘 다 답하면 고른 것을 둔다 — 비전이 한 번 못 답해도 그대로', () => {
    applyOtaPcs('a', true, true);
    set({ tgt: 'vision' });
    applyOtaPcs('a', true, false);
    expect(S()).toMatchObject({ tgt: 'vision', pcs: { motion: true, vision: true } });
  });

  it('Motion 이 늦게 답해도 사람이 고른 vision 은 그대로', () => {
    applyOtaPcs('a', false, true);
    set({ tgt: 'vision' });
    applyOtaPcs('a', true, true);
    expect(S().tgt).toBe('vision');
  });

  it('다른 로봇이면 앞 로봇의 답을 잇지 않는다', () => {
    applyOtaPcs('a', true, true);
    applyOtaPcs('b', true, false);
    expect(S().pcs).toEqual({ key: 'b', motion: true, vision: false });
  });

  it('보내는 중·재부팅 질문 중엔 대상을 바꾸지 않는다', () => {
    set({ tgt: 'vision', askReboot: true });
    applyOtaPcs('a', true, false);
    expect(S()).toMatchObject({ tgt: 'vision', pcs: null });
    set({ askReboot: false, prog: { phase: 'transfer', percentage: 1, acked: 0, total: 2 } });
    applyOtaPcs('a', true, false);
    expect(S().tgt).toBe('vision');
  });
});

describe('knownPcs — 못 물을 때는 배워 둔 것으로', () => {
  const one = { system: 'u24-x86_64' }, two = { system: 'u22-x86_64', visionSystem: 'u22-x86_64' };
  it('미연결: 비전 PC 를 본 적 없으면 하나, 본 적 있으면 둘, 처음 보는 로봇이면 모름', () => {
    expect(knownPcs(null, false, one)).toEqual({ motion: true, vision: false });
    expect(knownPcs(null, false, two)).toEqual({ motion: true, vision: true });
    expect(knownPcs(null, false, {})).toBeNull();
    expect(knownPcs(null, false, undefined)).toBeNull();
  });
  it('붙어 있으면 지금 답이 이긴다, 아무도 답하지 않으면 기억', () => {
    const live = { key: 'a', motion: true, vision: false };
    expect(knownPcs(live, true, one)).toEqual({ motion: true, vision: false });
    expect(knownPcs({ ...live, motion: false }, true, two)).toEqual({ motion: true, vision: true });
    expect(knownPcs(live, false, two)).toEqual({ motion: true, vision: true });
  });
  it('비전 PC 를 배워 둔 로봇이면 지금 답이 없어도 고르는 버튼과 고른 vision 이 남는다', () => {
    expect(knownPcs({ key: 'a', motion: true, vision: false }, true, two)).toEqual({ motion: true, vision: true });
    set({ tgt: 'vision', pcs: null, prog: null, sendingOpt: false, askReboot: false });
    applyOtaPcs('a', true, false, true);
    expect(S()).toMatchObject({ tgt: 'vision', pcs: { motion: true, vision: false } });
  });
  it('motionOnly 는 남은 vision 을 되돌리되 재부팅 질문 중엔 두고 본다', () => {
    set({ tgt: 'vision', askReboot: true, prog: null, sendingOpt: false });
    motionOnly();
    expect(S().tgt).toBe('vision');
    set({ askReboot: false });
    motionOnly();
    expect(S().tgt).toBe('motion');
  });
});

describe('pickRow — 고른 줄과 보낼 파일은 함께 바뀐다', () => {
  const usb = { uri: 'usb', name: 'core-v1.2612.0-u24-x86_64.rbq', size: 1 };
  beforeEach(() => set({ sel: null, file: usb, sigFor: 'usb', doneMsg: true, prog: null, sendingOpt: false }));
  it('받아 둔 줄이면 그 패키지, 안 받은 줄이면 비운다 — 앞서 고른 USB 파일이 남아 나가지 않는다', () => {
    pickRow('v1', FILE);
    expect(S()).toMatchObject({ sel: 'v1', file: FILE, sigFor: null, doneMsg: false });
    pickRow('v2', null);
    expect(S()).toMatchObject({ sel: 'v2', file: null });
  });
  it('보내는 중엔 파일을 바꾸지 않는다', () => {
    set({ prog: { phase: 'transfer', percentage: 1, acked: 0, total: 2 } });
    pickRow('v1', FILE);
    expect(S()).toMatchObject({ sel: 'v1', file: usb });
  });
});

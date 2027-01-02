import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';
const sent: number[][] = [];
vi.mock('@/lib/userCommand', () => ({ sendUserCommand: (_p: number, _c: number, args: number[] = []) => { sent.push(args); } }));
vi.mock('@/lib/robotState', () => ({ PROGRAM: { WalkReady: 1 }, WALKREADY_CMD: { GO_RECOVERY_READY: 1, FALL_RECOVERY_MOTION: 2, JOINT_LOCK_UNLOCK: 3, JOINT_SPACE_JOG: 4 } }));
import { jogHold, JOG_REPEAT_MS } from './recovery';

describe('관절 조그 — 누른 채 패널이 사라져도 멈춘다', () => {
  beforeEach(() => { sent.length = 0; vi.useFakeTimers(); });
  afterEach(() => { vi.useRealTimers(); });

  it('누름 → 뗌: 시작·정지 한 번씩', () => {
    const h = jogHold(4);
    h.start(true); h.stop(); h.dispose();
    expect(sent).toEqual([[4, 1, 1], [4, 0, 0]]);
  });

  it('누른 채 사라지면(onPressOut 없음) 정지를 보낸다 — 옛 로봇의 조그는 정지가 올 때까지 관절 한계까지 간다', () => {
    const h = jogHold(4);
    h.start(false); h.dispose();
    expect(sent).toEqual([[4, -1, 1], [4, 0, 0]]);
  });

  it('누르는 동안 시작을 되풀이하고, 떼면 그친다 — 로봇은 0.5 초 안 오면 관절을 세운다', () => {
    const h = jogHold(4);
    h.start(true); vi.advanceTimersByTime(JOG_REPEAT_MS * 5);
    expect(sent).toEqual(Array(6).fill([4, 1, 1]));
    h.stop(); vi.advanceTimersByTime(JOG_REPEAT_MS * 5); h.dispose();
    expect(sent.slice(6)).toEqual([[4, 0, 0]]);
  });

  it('안 누른 채 사라지면 아무것도 안 보낸다', () => {
    jogHold(4).dispose();
    expect(sent).toEqual([]);
  });
});

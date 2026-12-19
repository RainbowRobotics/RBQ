import { beforeEach, describe, expect, it, vi } from 'vitest';

vi.mock('./userCommand', () => ({ sendUserCommand: vi.fn() }));
vi.mock('./rest', () => ({ rest: {} }));
vi.mock('./simEngine', () => ({ simEngine: {} }));

import { frontFootIk, frontFootLeg } from './frontFootIk';
import { PROGRAM, QUADWALK_CMD } from './robotState';
import { sendUserCommand } from './userCommand';

const sent = () => (sendUserCommand as unknown as ReturnType<typeof vi.fn>).mock.calls.at(-1);

describe('frontFootIk', () => {
  beforeEach(() => { (sendUserCommand as unknown as ReturnType<typeof vi.fn>).mockClear(); });

  it('keeps the current command and gait IDs', () => {
    expect(QUADWALK_CMD.FRONT_FOOT_WORLD_IK).toBe(134);
    expect(QUADWALK_CMD.FRONT_FOOT_GESTURE).toBe(132);
    expect(QUADWALK_CMD.FRONT_FOOT_CONTROL).toBe(133);
    expect(frontFootLeg(52)).toBe('FR');
    expect(frontFootLeg(53)).toBe('FL');
    expect(frontFootLeg(55)).toBeUndefined();
    expect(frontFootLeg(56)).toBeUndefined();
    expect(frontFootLeg(undefined)).toBeUndefined();
  });

  it('uses the dedicated world-IK command for on and off', () => {
    frontFootIk.on();
    expect(sent()).toEqual([PROGRAM.QuadWalk, 134, [], [1]]);

    frontFootIk.off();
    expect(sent()).toEqual([PROGRAM.QuadWalk, 134, [], [0]]);
  });

  it('sends heading-frame movement through world IK with its cancellation signal', () => {
    const { signal } = new AbortController();
    frontFootIk.move(0.02, -0.01, 0.03, signal);
    expect(sent()).toEqual([
      PROGRAM.QuadWalk,
      134,
      [],
      [2],
      [0.02, -0.01, 0.03],
      { signal },
    ]);
  });
});

describe('joint control commands', () => {
  it('requests joint control directly without first requesting precision', () => {
    frontFootIk.joint();
    expect(sent()).toEqual([PROGRAM.QuadWalk, 134, [], [4], [], { replayOnReconnect: false }]);
  });
  it('sends held axes and release without replaying', () => {
    frontFootIk.jointAxes([0, -0.5, 0]);
    expect(sent()).toEqual([PROGRAM.QuadWalk, 134, [], [6], [0, -0.5, 0], { replayOnReconnect: false }]);
    frontFootIk.jointAxes([0, 0, 0]);
    expect(sent()).toEqual([PROGRAM.QuadWalk, 134, [], [6], [0, 0, 0], { replayOnReconnect: false }]);
  });
});

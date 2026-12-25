import { describe, expect, it } from 'vitest';
import { armInitRejectKey, armInitRejectReasons, armInitRejectSummary, armInitRejection } from './armInit';
import type { JointState } from './robotState';

const joint = (reply: number, connected = true) => ({ connected, statorTemp: reply }) as JointState;

describe('armInitRejection', () => {
  it('reads reason+1: 0 no reply, 1 OK, 5 NO_DRIVE', () => {
    expect(armInitRejection(joint(0), true)).toBeNull();
    expect(armInitRejection(joint(1), true)).toBeNull();
    expect(armInitRejection(joint(2), true)).toBe('NOT_IDLE');
    expect(armInitRejection(joint(5), true)).toBe('NO_DRIVE');
    expect(armInitRejection(joint(9), true)).toBe('REASON 8');
  });
  it('ignores the byte off RBA-1 (it is the motor temperature there) and on a disconnected axis', () => {
    expect(armInitRejection(joint(45), false)).toBeNull();
    expect(armInitRejection(joint(5, false), true)).toBeNull();
    expect(armInitRejection(undefined, true)).toBeNull();
  });
});

describe('armInitRejectSummary', () => {
  it('names the rejected axes and the reasons once', () => {
    const joints = [...Array(12).fill(joint(40)), joint(1), joint(5), joint(5), joint(1), joint(2), joint(1)];
    const key = armInitRejectKey(joints, true);
    const s = armInitRejectSummary(armInitRejectReasons(key));
    expect(s?.text).toBe('J1·J2·J4 NO_DRIVE·NOT_IDLE');
    expect(s?.hint).toContain('CAN');
    expect(armInitRejectSummary(armInitRejectReasons(key), (i) => `J${12 + i}`)?.text).toBe('J13·J14·J16 NO_DRIVE·NOT_IDLE');
  });
  it('is null when every axis accepted or did not answer', () => {
    const joints = [...Array(12).fill(joint(40)), joint(1), joint(1), joint(0), joint(1), joint(1), joint(1)];
    expect(armInitRejectSummary(armInitRejectReasons(armInitRejectKey(joints, true)))).toBeNull();
    expect(armInitRejectSummary(armInitRejectReasons(armInitRejectKey(joints.map(() => joint(5)), false)))).toBeNull();
  });
});

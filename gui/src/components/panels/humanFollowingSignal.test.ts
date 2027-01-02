import { describe, expect, it } from 'vitest';
import { displayFrontState, type FrontState } from './humanFollowingSignal';

const observation = (box?: number[], drag = false): FrontState => ({
  drag, image: false, color: '', label: '', overlay: { box, approved: false },
});
const initial = observation([0.2, 0.2, 0.4, 0.6]);

describe('person overlay', () => {
  it('holds small edge jitter and immediately reflects approval changes', () => {
    const next = observation([0.203, 0.198, 0.397, 0.602]);
    next.overlay.approved = true;
    expect(displayFrontState(initial, next).overlay).toEqual({ box: initial.overlay.box, approved: true });
  });
  it('displays a moving target immediately and does not accumulate slow-motion error', () => {
    let displayed = initial;
    for (let i = 1; i <= 100; ++i) {
      const next = observation(initial.overlay.box!.map((v, edge) => edge % 2 ? v : v + i / 1000));
      displayed = displayFrontState(displayed, next);
      expect(Math.abs(displayed.overlay.box![0] - next.overlay.box![0])).toBeLessThanOrEqual(0.004);
    }
    const turn = observation([0.12, 0.32, 0.32, 0.72]);
    expect(displayFrontState(displayed, turn).overlay.box).toEqual(turn.overlay.box);
  });
  it('clears on loss and never filters a first observation or a color box', () => {
    const lost = observation(), reacquired = observation([0.201, 0.201, 0.401, 0.601]);
    expect(displayFrontState(initial, lost)).toBe(lost);
    expect(displayFrontState(lost, reacquired)).toBe(reacquired);
    const color = { ...reacquired, drag: true };
    expect(displayFrontState(initial, color)).toBe(color);
    expect(displayFrontState(color, reacquired)).toBe(reacquired);
  });
});

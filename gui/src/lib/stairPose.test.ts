import { expect, it } from 'vitest';
import { StairPoseHistory } from './stairPose';
import type { RobotState } from './robotState';

function state(time: number, value: number, yaw = value): RobotState {
  return { time, gaitId: 4, joints: Array.from({length:12},()=>({position:value})),
    imu:{rpy:[value,value,0]}, worldRpy:[0,0,yaw], worldPos:[value,0,0] } as RobotState;
}

it('renders the source instant even when newer Motion has already arrived', () => {
  const h = new StairPoseHistory();
  h.push(state(10,0,3.13));
  expect(h.at(10.025)).toBeUndefined();
  h.push(state(10.050,0.5,-3.13));
  h.push(state(10.100,1));
  expect(h.at(10.025)!.joints[0]).toBeCloseTo(.25);
  expect(h.at(10.025)!.worldPos[0]).toBeCloseTo(.25);
  expect(Math.abs(h.at(10.025)!.rpy[2])).toBeCloseTo(Math.PI);
  h.push(state(10.15,1.3));
  expect(h.at(10.025)!.joints[0]).toBeCloseTo(.25);
});
it('omits unpaired, stale and previous-session samples', () => {
  const h = new StairPoseHistory();
  h.push(state(10,0)); h.push(state(10.3,.2));
  expect(h.at(10.15)).toBeUndefined();
  expect(h.at(10)).toBeDefined();
  h.push(state(10.8,.3)); expect(h.at(10)).toBeUndefined();
  h.clear(); expect(h.at(10.8)).toBeUndefined();
});

import type { RobotState } from './robotState';

type Vec3 = [number, number, number];
type ScenePose = { joints: number[]; rpy: Vec3; worldPos: Vec3; time: number };
const mix = (a: number, b: number, t: number) => a + (b-a)*t;
const angle = (a: number, b: number, t: number) =>
  a + Math.atan2(Math.sin(b-a), Math.cos(b-a))*t;

const CLOCK_BACKSTEP_S = 1;

export class StairPoseHistory {
  private frames: RobotState[] = [];
  private matched?: ScenePose;
  private revision = 0;
  private lastMotionTime = 0;
  private previousClockEnd = 0;

  get epoch() { return this.revision; }

  acceptsSampleTime(time: number) {
    return !this.previousClockEnd || time <= this.lastMotionTime + CLOCK_BACKSTEP_S;
  }

  clear() {
    ++this.revision;
    this.previousClockEnd = 0;
    this.frames.length = 0;
    this.matched = undefined;
  }

  push(frame: RobotState) {
    if (!(frame.time > 0) || !Number.isFinite(frame.time)) return;
    const last = this.frames[this.frames.length-1];
    if (frame.time < this.lastMotionTime - CLOCK_BACKSTEP_S) {
      const oldEnd = Math.max(this.previousClockEnd, this.lastMotionTime);
      this.clear();
      this.previousClockEnd = oldEnd;
    } else if (last && frame.time <= last.time) return;
    this.lastMotionTime = frame.time;
    if (frame.time >= this.previousClockEnd) this.previousClockEnd = 0;
    this.frames.push(frame);
    if (this.frames.length > 32) this.frames.shift();
  }

  at(time: number): ScenePose | undefined {
    const last = this.frames[this.frames.length-1];
    if (!last || !(time > 0) || time > last.time || last.time-time > 0.7) return;
    if (this.matched?.time === time) return this.matched;
    const i = this.frames.findIndex(f => f.time >= time);
    const b = this.frames[i];
    const a = b?.time === time ? b : this.frames[i-1];
    if (!a || !b || b.time-a.time > 0.100 || a.gaitId !== b.gaitId ||
        a.joints.length < 12 || a.joints.length !== b.joints.length) return;
    const t = a === b ? 0 : (time-a.time)/(b.time-a.time);
    const pose: ScenePose = {
      joints: a.joints.map((j,k) => angle(j.position,b.joints[k].position,t)),
      rpy: [angle(a.imu.rpy[0],b.imu.rpy[0],t), angle(a.imu.rpy[1],b.imu.rpy[1],t),
            angle(a.worldRpy[2],b.worldRpy[2],t)],
      worldPos: [mix(a.worldPos[0],b.worldPos[0],t), mix(a.worldPos[1],b.worldPos[1],t),
                 mix(a.worldPos[2],b.worldPos[2],t)],
      time,
    };
    this.matched = pose;
    return pose;
  }
}

export const stairPoseHistory = new StairPoseHistory();

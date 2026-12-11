import { sendUserCommand } from './userCommand';
import { PROGRAM, QUADWALK_CMD } from './robotState';
import { RL_GAIT } from './gait';

export const FRONT_FOOT_GAIT_LEG: Record<number, 'FR' | 'FL'> = {
  [RL_GAIT.RL_3LEG_FR_CONTROL_BASE_CMD]: 'FR',
  [RL_GAIT.RL_3LEG_FL_CONTROL_BASE_CMD]: 'FL',
};
export const frontFootLeg = (gaitId: number | undefined) => (gaitId == null ? undefined : FRONT_FOOT_GAIT_LEG[gaitId]);
export const JOG_STEP = 0.02;
export const JOG_PERIOD_MS = 250;
export const jogStep = (s: number) => JOG_STEP * Math.pow(3, Math.min(1, Math.max(-1, s)));
export const basicJogSpeed = (scale: number) => Math.pow(scale > 0 ? 1.5 : 3, scale);

export const JOG_ARROW_LINGER_MS = 500;
export const JOG_ARROW_LEN = 0.18;
export const jogIndicator: { dir: [number, number, number] | null; held: boolean; until: number } = { dir: null, held: false, until: 0 };
export const jogArrowVisible = () => !!jogIndicator.dir && (jogIndicator.held || Date.now() < jogIndicator.until);

export const frontFootIk = {
  joint: () => sendUserCommand(PROGRAM.QuadWalk, QUADWALK_CMD.FRONT_FOOT_WORLD_IK,
    [], [4], [], { replayOnReconnect: false }),
  jointAxes: (axes: [number, number, number], signal?: AbortSignal) => sendUserCommand(PROGRAM.QuadWalk, QUADWALK_CMD.FRONT_FOOT_WORLD_IK,
    [], [6], axes, { replayOnReconnect: false, ...(signal && { signal }) }),
  on: () => sendUserCommand(PROGRAM.QuadWalk, QUADWALK_CMD.FRONT_FOOT_WORLD_IK, [], [1]),
  off: () => sendUserCommand(PROGRAM.QuadWalk, QUADWALK_CMD.FRONT_FOOT_WORLD_IK, [], [0]),
  move: (dx: number, dy: number, dz: number, signal?: AbortSignal) =>
    sendUserCommand(PROGRAM.QuadWalk, QUADWALK_CMD.FRONT_FOOT_WORLD_IK, [], [2], [dx, dy, dz], signal ? { signal } : undefined),
};

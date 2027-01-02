import { rest } from '@/lib/rest';
import { PROGRAM, QUADWALK_CMD } from '@/lib/robotState';
import { simEngine } from '@/lib/simEngine';

export const RL_GAIT = {
  RL_TROT: 30,
  RL_3LEG_FR_CONTROL_BASE_CMD: 52,
  RL_3LEG_FL_CONTROL_BASE_CMD: 53,
  RL_TROT_RUN: 45,
  RL_WALK_VISION: 48,
  RL_WALK: 49,
  RL_TROT_ECO: 50,
  RL_TROT_VISION_ECO: 51,
} as const;
const QUADWALK_POLICY_CHANGE = 125;
const QUADWALK_SYS_ID = 115;

export const gait = {
  frontFootGesture: (gesture: number) => simEngine.active ? Promise.resolve(undefined) : rest.commandStruct('', PROGRAM.QuadWalk,
    QUADWALK_CMD.FRONT_FOOT_GESTURE, { char: [gesture] }),
  frontFootBasicAxes: (axes: [number, number, number], signal: AbortSignal) => simEngine.active ? Promise.resolve(undefined) : rest.commandStruct('', PROGRAM.QuadWalk,
    QUADWALK_CMD.FRONT_FOOT_CONTROL, { char: [0], float: axes }, { signal, replayOnReconnect: false }),
  frontFootInteraction: (pressed: boolean) => simEngine.active ? Promise.resolve(undefined) : rest.commandStruct('', PROGRAM.QuadWalk,
    QUADWALK_CMD.FRONT_FOOT_CONTROL, { char: [2, pressed ? 1 : 2], float: [0, 0, 0] }, { replayOnReconnect: false }),
  aiWalk(ip: string, id: number, force = false) {
    if (id < 30 || id >= 80) return Promise.resolve(undefined);
    if (simEngine.active && simEngine.aiWalk(id)) return Promise.resolve(undefined);
    return rest.commandStruct(ip, PROGRAM.QuadWalk, QUADWALK_POLICY_CHANGE, { char: [id], force });
  },
  zmpCalibrate: (ip: string) => rest.commandStruct(ip, PROGRAM.QuadWalk, QUADWALK_SYS_ID, { int: [10] }),
};

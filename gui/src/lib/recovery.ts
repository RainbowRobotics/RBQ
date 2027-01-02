import { sendUserCommand } from '@/lib/userCommand';
import { PROGRAM, WALKREADY_CMD } from '@/lib/robotState';

export const recovery = {
  clearErrors: () =>
    sendUserCommand(PROGRAM.WalkReady, WALKREADY_CMD.GO_RECOVERY_READY),
  autoRecovery: () =>
    sendUserCommand(PROGRAM.WalkReady, WALKREADY_CMD.FALL_RECOVERY_MOTION),
  lockJoint: (jointId: number, lock: boolean) =>
    sendUserCommand(PROGRAM.WalkReady, WALKREADY_CMD.JOINT_LOCK_UNLOCK, [jointId, lock ? 1 : 0]),
  startJog: (jointId: number, positive: boolean) =>
    sendUserCommand(PROGRAM.WalkReady, WALKREADY_CMD.JOINT_SPACE_JOG, [jointId, positive ? 1 : -1, 1]),
  stopJog: (jointId: number) =>
    sendUserCommand(PROGRAM.WalkReady, WALKREADY_CMD.JOINT_SPACE_JOG, [jointId, 0, 0]),
};

export const JOG_REPEAT_MS = 200;

export function jogHold(jointId: number) {
  let timer: ReturnType<typeof setInterval> | undefined;
  const release = () => { clearInterval(timer); timer = undefined; recovery.stopJog(jointId); };
  return {
    start: (positive: boolean) => {
      clearInterval(timer);
      const send = () => recovery.startJog(jointId, positive);
      timer = setInterval(send, JOG_REPEAT_MS);
      send();
    },
    stop: release,
    dispose: () => { if (timer !== undefined) release(); },
  };
}

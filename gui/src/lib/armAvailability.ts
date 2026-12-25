import type { RobotState, PduState } from './robotState';

export function armAvailable(robot: RobotState | undefined, pdu: PduState | undefined, simulation = false) {
  const joints = robot?.joints.slice(12, 18) ?? [];
  const powered = simulation || pdu?.fetAdd === true;
  return !!robot?.attached.arm && powered && joints.length === 6 && joints.every(j => j.connected);
}

export const armPowerOff = (pdu: PduState | undefined, simulation = false) => !simulation && pdu?.fetAdd === false;

export function armJointDown(j: { connected: boolean } | undefined, powerOff: boolean): 'off' | 'lost' | null {
  if (powerOff) return 'off';
  return j && !j.connected ? 'lost' : null;
}

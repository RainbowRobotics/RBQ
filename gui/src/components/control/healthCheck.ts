import type { RobotState } from '@/lib/robotState';

export function healthCheckBlock(robot: Pick<RobotState, 'gaitId'> | undefined): string | null {
  if (!robot) return '로봇 상태를 받고 있지 않습니다';
  const g = robot.gaitId;
  if (g === 1 || g === 2 || g >= 30) return null;
  return g <= 0 ? '로봇이 서 있지 않습니다 — 세운 뒤 다시 누르세요.' : '로봇이 걷거나 다른 동작을 하는 중입니다 — STAND 로 세운 뒤 다시 누르세요.';
}

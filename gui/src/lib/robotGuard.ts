export type RobotGuard = { expected(): string | null; other(found: string, ip: string): boolean; mismatch(found: string): void };

let guard: RobotGuard = { expected: () => null, other: () => false, mismatch: () => {} };

export function setRobotGuard(g: RobotGuard) { guard = g; }
export const robotGuard = (): RobotGuard => guard;

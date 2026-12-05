import type { JointState } from './robotState';

const REASONS = ['OK', 'NOT_IDLE', 'ALIGNING', 'NO_CAL', 'NO_DRIVE'] as const;

export function armInitRejection(j: JointState | undefined, rba1: boolean): string | null {
  if (!rba1 || !j?.connected) return null;
  const reply = j.statorTemp;
  if (!(reply > 1)) return null;
  return REASONS[reply - 1] ?? `REASON ${reply - 1}`;
}

export function armInitHint(reason: string): string {
  switch (reason) {
    case 'NO_DRIVE': return '구동 권한을 얻지 못함 — CAN 버스오프일 수 있습니다. 팔 CAN 종단 저항·배선을 확인하고 팔 전원을 껐다 켜세요.';
    case 'NOT_IDLE': return '보드가 대기 상태가 아님 — 팔 전원을 껐다 켠 뒤 다시 기동하세요.';
    case 'ALIGNING': return '보드가 정렬 중 — 잠시 뒤 다시 기동하세요.';
    case 'NO_CAL': return '보드에 캘리브레이션 값이 없음 — 펌웨어 담당에게 문의하세요.';
    default: return '보드가 기동을 거절했습니다 — Motion 로그의 GENERAL_STATUS 줄을 확인하세요.';
  }
}

export function armInitRejectSummary(reasons: (string | null)[],
  name: (i: number) => string = (i) => `J${i}`): { text: string; hint: string } | null {
  const rejected = reasons.map((r, i) => ({ i, r })).filter((x): x is { i: number; r: string } => !!x.r);
  if (!rejected.length) return null;
  const kinds = [...new Set(rejected.map((x) => x.r))];
  return { text: `${rejected.map((x) => name(x.i)).join('·')} ${kinds.join('·')}`, hint: armInitHint(kinds[0]) };
}

export const armInitRejectKey = (joints: (JointState | undefined)[] | undefined, rba1: boolean): string =>
  (joints ?? []).slice(12, 18).map((j) => armInitRejection(j, rba1) ?? '').join('|');
export const armInitRejectReasons = (key: string): (string | null)[] => key.split('|').map((r) => r || null);

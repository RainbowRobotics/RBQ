import type { PduState } from '@/lib/robotState';
import type { PduFdState } from '@/lib/pduFd';

export type PduTemp = { nm: string; value: number | null; warn: number };

const FD_POINTS: { nm: string; warn: number }[] = [
  { nm: '배터리 좌', warn: 55 }, { nm: '배터리 우', warn: 55 },
  { nm: '상판 전원', warn: 85 }, { nm: 'PDU 전원', warn: 85 }, { nm: 'PDU 신호', warn: 80 },
];

export function pduTemps(pdu: Pick<PduState, 'tempPdu' | 'tempPs' | 'batSwL' | 'batSwR'>, canFd: boolean, fd: PduFdState | null): PduTemp[] {
  if (!canFd) return [{ nm: 'PDU', value: pdu.tempPdu, warn: 70 }, { nm: 'PS', value: pdu.tempPs, warn: 70 }];
  const at = (i: number): number | null => {
    if ((i === 0 && !pdu.batSwL) || (i === 1 && !pdu.batSwR)) return null;
    const v = fd?.temperature.find((x) => x.index === i)?.value;
    return v ?? (i === 0 ? pdu.tempPdu : i === 1 ? pdu.tempPs : null);
  };
  return FD_POINTS.map((p, i) => ({ ...p, value: at(i) }));
}

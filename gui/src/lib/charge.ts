import { isRobotCharging, type ChargeAvg, type PduState } from '@/lib/robotState';

export const PACK_AH = 9;
export const TAIL_MAX_MIN = 100;
const PACK_CHARGING_A = 0.5;
const NO_CURRENT_GRACE_MS = 20_000;
const NO_CURRENT_BELOW_PCT = 95;
const NO_VALUE_A = 300;

export function packInAmps(pdu: PduState): number {
  let a = 0;
  if (pdu.batSwL && Math.abs(pdu.rails.batL.a) < NO_VALUE_A) a -= pdu.rails.batL.a;
  if (pdu.batSwR && Math.abs(pdu.rails.batR.a) < NO_VALUE_A) a -= pdu.rails.batR.a;
  return a;
}

export function chargeMinutes(fromPct: number, toPct: number, packs: number, amps: number): number {
  return Math.max(1, Math.round(((toPct - fromPct) / 100) * PACK_AH * packs / amps * 60));
}

export function robotCharging(fd: boolean, packAvg: ChargeAvg | null | undefined, railAvg: ChargeAvg | null | undefined, plugged = false): boolean {
  return fd ? !!packAvg && packAvg.a > PACK_CHARGING_A : plugged || isRobotCharging(railAvg);
}

export type ChargeIssue = 'no-current' | 'one-pack' | 'no-pack';
export type ChargeView = {
  charging: boolean;
  amps: number | null;
  to80Min: number | null;
  tail: boolean;
  issues: ChargeIssue[];
};

export function chargeView(i: {
  fd: boolean; pdu?: PduState; pct: number | null;
  packAvg?: ChargeAvg | null; railAvg?: ChargeAvg | null; plugSince?: number | null; now: number;
}): ChargeView {
  const charging = robotCharging(i.fd, i.packAvg, i.railAvg, i.plugSince != null);
  if (!i.fd || !i.pdu) return { charging, amps: null, to80Min: null, tail: false, issues: [] };
  const packs = (i.pdu.batSwL ? 1 : 0) + (i.pdu.batSwR ? 1 : 0);
  const issues: ChargeIssue[] = [];
  if (packs === 0) issues.push('no-pack');
  else if (packs === 1) issues.push('one-pack');
  if (!charging && i.pct != null && i.pct < NO_CURRENT_BELOW_PCT && i.plugSince != null && i.now - i.plugSince >= NO_CURRENT_GRACE_MS) issues.push('no-current');
  const amps = charging && i.packAvg ? i.packAvg.a : null;
  const to80Min = amps && packs > 0 && i.pct != null && i.pct < 80 ? chargeMinutes(i.pct, 80, packs, amps) : null;
  return { charging, amps, to80Min, tail: charging && i.pct != null && i.pct < 100, issues };
}

export type PackView = {
  detected: boolean;
  pct: number | null; volt: number | null;
  amps: number | null;
  temp: number | null;
  state: 'charging' | 'not-charging' | 'full' | 'in-use' | null;
};

export function packViews(pdu: PduState | undefined, packs: { pct: number }[] | undefined, charging: boolean): [PackView, PackView] {
  const one = (i: 0 | 1): PackView => {
    if (!pdu || !(i === 0 ? pdu.batSwL : pdu.batSwR)) return { detected: false, pct: null, volt: null, amps: null, temp: null, state: null };
    const r = i === 0 ? pdu.rails.batL : pdu.rails.batR;
    const amps = Math.abs(r.a) < NO_VALUE_A ? -r.a : null;
    const pct = packs?.[i] ? Math.min(100, packs[i].pct) : null;
    const state = pct != null && pct >= 100 && !(charging && amps != null && amps > PACK_CHARGING_A) ? 'full'
      : !charging ? 'in-use' : amps != null && amps > PACK_CHARGING_A ? 'charging' : 'not-charging';
    return { detected: true, pct, volt: r.v > 0 ? r.v : null, amps, temp: i === 0 ? pdu.tempPdu : pdu.tempPs, state };
  };
  return [one(0), one(1)];
}

import type { BlackboxSession } from '@/lib/blackbox';
import { t } from '@/lib/i18n';

export type LinkTone = 'ok' | 'warn' | 'bad' | 'none';
export type LinkCard = { v: string; tone: LinkTone };

export const JOY_STALL_MS = 300;
export const JOY_CUT_MS = 500;
export const JOY_HELD = 0.1;
export const JOY_BAD_RATIO = 0.1;
export const RTT_WARN_MS = 300;
export const RTT_BAD_MS = 500;

const NONE: LinkCard = { v: '-', tone: 'none' };

function chanOpt(s: BlackboxSession, f: number, name: string): number | undefined {
  const col = s.cols.get(name);
  if (col === undefined || f < 0 || f >= s.frameCount) return col === undefined ? undefined : 0;
  return s.data[f * s.numCols + col];
}

export function joyLinkCard(s: BlackboxSession, f: number): LinkCard {
  const v = (n: string) => chanOpt(s, f, n);
  const age = v('link.joy.age_ms');
  if (age === undefined) return NONE;
  const held = ['joy.l_ud', 'joy.l_rl', 'joy.r_ud', 'joy.r_rl'].some((n) => Math.abs(v(n) ?? 0) >= JOY_HELD);
  if (age > JOY_CUT_MS && held) return { v: `${t('끊김')} ${(age / 1000).toFixed(1)}s`, tone: 'bad' };
  if (age > JOY_STALL_MS && held) return { v: `${t('지연')} ${(age / 1000).toFixed(1)}s`, tone: 'warn' };
  if ((v('link.owner') ?? 0) < 0.5) return NONE;
  const lost = Math.max(0, v('link.joy.lost_hz') ?? -1);
  const late = Math.max(0, v('link.joy.late_hz') ?? -1);
  const reord = Math.max(0, v('link.joy.reordered_hz') ?? -1);
  const rxAll = Math.max(0, v('link.joy.rx_hz') ?? 0);
  if (lost + late + reord > 0 && (lost + late + reord) / Math.max(1, rxAll + lost) >= JOY_BAD_RATIO) {
    const parts = [lost > 0 ? `${t('손실')} ${lost.toFixed(0)}` : '', late > 0 ? `${t('늦음')} ${late.toFixed(0)}` : ''].filter(Boolean);
    return { v: parts.join('·'), tone: 'warn' };
  }
  const rx = v('link.joy.rx_hz') ?? 0;
  return rx > 0 ? { v: `${rx.toFixed(0)}/s`, tone: 'ok' } : { v: t('대기'), tone: 'none' };
}

export function rttCard(s: BlackboxSession, f: number): LinkCard {
  const ms = chanOpt(s, f, 'link.rtt_srtt_ms');
  if (ms === undefined || ms < 0) return NONE;
  return { v: `${ms.toFixed(0)} ms`, tone: ms >= RTT_BAD_MS ? 'bad' : ms >= RTT_WARN_MS ? 'warn' : 'ok' };
}

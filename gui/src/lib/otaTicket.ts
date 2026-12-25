import { isDemo } from './demoFlag';
import { otaRemoveOption, otaTransfer, type OtaFile, type OtaHandle, type OtaProgress } from './ota';
import { rest } from './rest';
import { robotGuard } from './robotGuard';
import { viaRemote } from './robotTunnel';
import { useRobot } from '@/store/robot';

const TICKET_REJECTED = /install ticket|option ticket/;

async function ticketFor(ip: string, what: { fileName: string } | { remove: true }): Promise<string | null> {
  if (isDemo()) return null;
  try { return (await rest.optionTicket(ip, what)).ticket || null; } catch { return null; }
}

async function sameRobotCheck(): Promise<(() => Promise<boolean>) | undefined> {
  const { ip } = useRobot.getState();
  const serial = async () => String((await rest.serialNumber(ip)).serial_number ?? '').trim();
  const want = (viaRemote() ? null : robotGuard().expected()) ?? await serial().catch(() => null);
  return want === null ? undefined : async () => (await serial()) === want;
}

export function otaSend(ip: string, file: OtaFile, onProgress: (p: OtaProgress) => void, alts: OtaFile[] = []): OtaHandle {
  let cur: OtaHandle | null = null;
  let cancelled = false;
  const done = (async () => {
    const same = await sameRobotCheck();
    const ticket = alts.length ? null : await ticketFor(ip, { fileName: file.name });
    if (cancelled) throw new Error('cancelled');
    if (ticket) {
      cur = otaTransfer(ip, file, onProgress, alts, ticket, same);
      try { return await cur.done; } catch (e) {
        if (cancelled || !TICKET_REJECTED.test(String(e))) throw e;
      }
      if (cancelled) throw new Error('cancelled');
    }
    cur = otaTransfer(ip, file, onProgress, alts, undefined, same);
    return cur.done;
  })();
  return { done, cancel: () => { cancelled = true; cur?.cancel(); } };
}

export async function otaRemove(ip: string): Promise<{ name: string }> {
  const ticket = await ticketFor(ip, { remove: true });
  if (ticket) {
    try { return await otaRemoveOption(ip, undefined, ticket); } catch (e) {
      if (!TICKET_REJECTED.test(String(e))) throw e;
    }
  }
  return otaRemoveOption(ip);
}

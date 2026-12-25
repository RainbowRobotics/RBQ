import { Toggle } from '@/components/ui/controls';
import { notify } from '@/components/DoneToast';
import { LEG_OFF_OK, askOffToggle, type ConfirmReq } from '@/components/panels/PowerPanel';
import { useRobot } from '@/store/robot';
import { t } from '@/lib/i18n';

export type PowerSwitch = {
  nm: string; sub: string; on: boolean; ask: 'always' | 'off' | 'never'; legGuard?: boolean;
  fire: (next: boolean) => Promise<unknown>;
};

export function changePower(sw: PowerSwitch, next: boolean, request: (r: ConfirmReq) => void) {
  const legBlocked = (next: boolean) => {
    const { gait } = useRobot.getState();
    if (!sw.legGuard || next || LEG_OFF_OK.includes(gait)) return false;
    notify(t('현재 {gait} — 비기립(SITTING/CONTROL_OFF/FALL)에서만 끌 수 있음').replace('{gait}', gait), 'warn');
    return true;
  };
  const send = (next: boolean) => {
    if (legBlocked(next)) return;
    sw.fire(next).catch((e) => notify(`${sw.nm} — ${e?.message ?? e}`, 'warn'));
  };
  if (legBlocked(next)) return;
  if (sw.ask === 'off') askOffToggle(sw.nm, send, request)(next);
  else if (sw.ask === 'never') send(next);
  else request({
    title: next ? t('정말 켤까요?') : t('정말 끌까요?'), message: `${sw.nm} — ${sw.sub}`,
    confirmLabel: next ? t('켜기') : t('끄기'), danger: !next, run: () => send(next),
  });
}

export function PowerRowSwitch({ sw, disabled, request }: { sw: PowerSwitch; disabled: boolean; request: (r: ConfirmReq) => void }) {
  return <Toggle value={sw.on} disabled={disabled} onChange={(next) => changePower(sw, next, request)} accessibilityLabel={sw.nm} />;
}

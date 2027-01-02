import { Toggle } from '@/components/ui/controls';
import { notify } from '@/components/DoneToast';
import { legOffBlocked, askOffToggle, type ConfirmReq } from '@/components/panels/PowerPanel';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

export type PowerSwitch = {
  nm: string; sub: string; on: boolean; ask: 'always' | 'off' | 'never'; legGuard?: boolean; offMsg?: string;
  fire: (next: boolean) => Promise<unknown>;
};

export function changePower(sw: PowerSwitch, next: boolean, request: (r: ConfirmReq) => void) {
  const legBlocked = (next: boolean) => !!sw.legGuard && !next && legOffBlocked();
  const send = (next: boolean) => {
    if (legBlocked(next)) return;
    sw.fire(next).catch((e) => notify(`${sw.nm} — ${restErrorText(e)}`, 'warn'));
  };
  if (legBlocked(next)) return;
  if (sw.ask === 'off') askOffToggle(sw.nm, send, request, sw.offMsg)(next);
  else if (sw.ask === 'never') send(next);
  else request({
    title: next ? t('정말 켤까요?') : t('정말 끌까요?'), message: `${sw.nm} — ${sw.sub}`,
    confirmLabel: next ? t('켜기') : t('끄기'), danger: !next, run: () => send(next),
  });
}

export function PowerRowSwitch({ sw, disabled, request }: { sw: PowerSwitch; disabled: boolean; request: (r: ConfirmReq) => void }) {
  return <Toggle value={sw.on} disabled={disabled} onChange={(next) => changePower(sw, next, request)} accessibilityLabel={sw.nm} />;
}

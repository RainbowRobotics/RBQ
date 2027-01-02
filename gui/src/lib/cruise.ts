import { sendUserCommand } from './userCommand';
import { PROGRAM, QUADWALK_CMD, CRUISE, CRUISE_GAIT_IDS } from './robotState';
import { t } from './i18n';
import { notify } from '@/components/DoneToast';
import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import type { ButtonRole } from '@/lib/gamepad/profiles';
import { restErrorText } from '@/lib/errorText';


export const cruiseRun = (mode: number) =>
  sendUserCommand(PROGRAM.QuadWalk, QUADWALK_CMD.CRUISE_VEL_SET, [], [mode])
    .catch((e) => notify(`${t('크루즈 컨트롤')} — ${restErrorText(e)}`, 'warn'));

export function maybeCruise(role: ButtonRole | undefined): boolean {
  if (!role || !useSettings.getState().gpCruise) return false;
  const gid = useRobot.getState().robot?.gait_id;
  if (gid == null || !CRUISE_GAIT_IDS.has(gid)) return false;
  if (role === 'DPAD_U') { cruiseRun(CRUISE.INCREASE); return true; }
  if (role === 'DPAD_D') { cruiseRun(CRUISE.DECREASE); return true; }
  if (role === 'R3') { cruiseRun(CRUISE.START); return true; }
  return false;
}

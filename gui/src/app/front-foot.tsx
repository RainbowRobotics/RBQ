import { Screen } from '@/components/Screen';
import { HubHeader } from '@/components/hub/HubHeader';
import { FrontFootWorkspace } from '@/components/panels/FrontFootWorkspace';
import { frontFootLeg } from '@/lib/frontFootIk';
import { t } from '@/lib/i18n';
import { goTop } from '@/lib/nav';
import { useFrontFootMode } from '@/store/frontFootMode';
import { useTelemetry } from '@/store/telemetry';
import { useRobot } from '@/store/robot';

export default function FrontFoot() {
  const leg = useRobot((s) => frontFootLeg(s.robot?.gait_id));
  const jointOn = useTelemetry((s) => s.frontFootRef?.controlMode === 4);
  const precise = useTelemetry((s) => s.frontFootRef?.controlMode === 3 || !!s.frontFootRef?.active);
  const mode = jointOn ? '관절 제어' : precise ? '정밀 제어' : '기본 제어';
  return (
    <Screen>
      <HubHeader title={t('앞발 조작')} subtitle={`3Leg ${leg ?? ''} · ${t(mode)}`} />
      <FrontFootWorkspace onExit={() => { useFrontFootMode.getState().setMode(null); goTop('/'); }} />
    </Screen>
  );
}

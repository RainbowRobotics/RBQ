import { useEffect, useRef, useState } from 'react';
import { View, Text } from 'react-native';
import { ActTile } from '@/components/control/overlays';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { RBAlert } from '@/rb/components/RBDialog';
import { RbModal } from '@/rb/components/RBOverlayModal';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { SBtn } from './settings/common';
import { RBSwitch } from '@/rb/components/RBSwitch';
import { RBBadge } from '@/rb/components/RBBadge';
import { actions, rest, VISION_PROGRAM } from '@/lib/rest';
import { PROGRAM, QUADWALK_CMD } from '@/lib/robotState';
import { webrtcClient } from '@/lib/webrtcClient';
import { useTelemetry } from '@/store/telemetry';
import { getLiveAlerts, useRobot } from '@/store/robot';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

type Action = 'appOn' | 'appOff' | 'start' | 'stop';
const slot = VISION_PROGRAM.HumanFollowing;
export const followingAppRunning = (s: ReturnType<typeof useTelemetry.getState>) => s.visionConn === 'connected' ? s.visionPrograms?.[slot]?.running : undefined;
export const following = (s: ReturnType<typeof useTelemetry.getState>) => s.motionConn === 'connected' ? s.robot?.followingRunning : undefined;

export function FollowingStartAlert({ message, onMessage }: { message: string; onMessage: (message: string) => void }) {
  const insets = useSafeAreaInsets();
  useEffect(() => useRobot.subscribe((s, prev) => {
    if (s.alertSeq === prev.alertSeq || !s.isMine || s.conn !== 'connected') return;
    const alerts = getLiveAlerts();
    const line = alerts[alerts.length - 1];
    if (line?.process === 'QuadWalk' && line.msg.startsWith('Person following unavailable:'))
      onMessage(line.msg.endsWith('tag position unavailable')
        ? t('태그 위치를 받지 못했습니다. 태그 전원과 수신기 연결을 확인한 뒤 다시 시작하세요.')
        : t('추종 목표를 받지 못했습니다. 태그 연결 또는 전방 카메라의 대상을 확인하세요.'));
  }), [onMessage]);
  useEffect(() => () => onMessage(''), [onMessage]);
  if (!message) return null;
  const close = () => onMessage('');
  return <RbModal visible onRequestClose={close}>
    <View style={{ position: 'absolute', top: insets.top, bottom: insets.bottom, left: insets.left, right: insets.right }}>
      <RBAlert open title={t('추종을 시작하지 못했습니다')} description={message} buttonText={t('확인')}
        onConfirm={close} onOpenChange={open => { if (!open) close(); }} />
    </View>
  </RbModal>;
}

export function HumanFollowingControls({ control, onApplied, startError, onStartError }: {
  control: 'app' | 'walk' | 'stop'; onApplied?: () => void; startError?: string; onStartError?: (message: string) => void;
}) {
  const { c, fonts } = useTheme();
  const ip = useRobot(s => s.ip);
  const app = useTelemetry(followingAppRunning);
  const walk = useTelemetry(following);
  const ready = useTelemetry(s => s.motionConn === 'connected' && s.robot?.followingStartReady === true);
  const controlOff = useTelemetry(s => s.motionConn === 'connected' && s.robot?.conStart === false);
  const [confirm, setConfirm] = useState(false);
  const [pending, setPending] = useState<Action | null>(null);
  const busy = useRef<Action | null>(null);
  const request = useRef(0);
  const [error, setError] = useState('');
  useEffect(() => { webrtcClient.ensureConnected(ip); }, [ip]);

  useEffect(() => {
    if (!pending) return;
    const applied = pending === 'appOn' ? app === true : pending === 'appOff' ? app === false :
      pending === 'start' ? walk === true : walk === false;
    if (applied) { busy.current = null; setPending(null); onApplied?.(); return; }
  }, [pending, walk, app, onApplied]);

  useEffect(() => {
    if (!pending) return;
    if (pending === 'start' && startError) {
      busy.current = null;
      setPending(null);
      return;
    }
    const timer = setTimeout(() => {
      busy.current = null;
      setPending(null);
      if (pending === 'start') onStartError?.(t('추종 시작을 확인하지 못했습니다. 태그 연결 또는 전방 카메라의 대상과 로봇 상태를 확인하세요.'));
      else setError(pending === 'stop' ? t('중지가 확인되지 않았습니다. 패드 B로 중지하세요.') :
        t('상태 변경을 확인하지 못했습니다. 연결 상태를 확인하세요.'));
    }, pending === 'stop' ? 2000 : 8000);
    return () => clearTimeout(timer);
  }, [pending, startError, onStartError]);

  async function send(action: Action) {
    setConfirm(false);
    const r = useRobot.getState();
    const s = useTelemetry.getState();
    if (busy.current && action !== 'stop') return;
    const reportError = action === 'start' && onStartError ? onStartError : setError;
    if (r.ip !== ip || r.conn !== 'connected' || (action !== 'stop' && r.via !== 'direct') || !r.isMine) {
      reportError(t('로봇 연결과 조종 권한을 확인하세요.'));
      return;
    }
    const fresh = s.motionConn === 'connected' && Date.now() - (s.lastRobotAt ?? 0) < 3000;
    const on = followingAppRunning(s), running = following(s);
    if ((action === 'appOn' && on !== false) ||
        (action === 'appOff' && !(on && fresh && (running === false || s.robot?.conStart === false))) ||
        (action === 'start' && !(on && fresh && running === false && s.robot?.followingStartReady)) ||
        (action === 'stop' && running !== true)) {
      reportError(t('로봇 상태를 다시 확인하세요.'));
      return;
    }
    const id = ++request.current;
    busy.current = action;
    setPending(action);
    setError('');
    try {
      if (action === 'appOn' || action === 'appOff') await actions.visionProgram(ip, slot, action === 'appOn');
      else await rest.commandStruct(ip, PROGRAM.QuadWalk, QUADWALK_CMD.HUMAN_FOLLOWING, { char: [action === 'start' ? 1 : 0] });
    } catch (e) {
      if (request.current === id && busy.current === action) {
        busy.current = null;
        setPending(null);
        reportError(action === 'stop' ? t('중지가 확인되지 않았습니다. 패드 B로 중지하세요.') : restErrorText(e));
      }
    }
  }

  if (control === 'stop' && !walk) return null;
  const notice = (pending || error) ? <Text accessibilityLiveRegion="polite" style={{ fontFamily: fonts.ui, color: error ? c.redTx : c.muted }}>{pending === 'stop' ? t('중지 요청 중 · 계속 움직이면 패드 B를 누르세요.') : pending ? t('상태 확인 중') : error}</Text> : null;
  return <View style={{ gap: 4, marginBottom: 6 }}>
    {control === 'app' && <View style={{ flexDirection: 'row', alignItems: 'center', gap: 8, paddingVertical: 4 }}>
      <View style={{ width: 30, height: 30, borderRadius: 8, alignItems: 'center', justifyContent: 'center', backgroundColor: c.elev }}>
        <Icon name="track" size={18} color={c.accent} />
      </View>
      <Text style={{ flex: 1, fontFamily: fonts.ui, fontSize: 15, color: c.text, fontWeight: '700' }}>{t('사람 추종 앱')}</Text>
      <RBBadge type="soft" color={app ? 'green' : 'gray'}>{app == null ? t('상태 확인 중') : app ? t('실행 중') : t('꺼짐')}</RBBadge>
      <RBSwitch checked={app === true} accessibilityLabel={app ? t('앱 끄기') : t('앱 켜기')}
        disabled={!!pending || app == null || (app && walk !== false && !controlOff)} onCheckedChange={on => send(on ? 'appOn' : 'appOff')} />
    </View>}
    {control === 'walk' && <ActTile icon={walk ? 'pause' : 'track'} label={walk ? t('추종 중지') : pending === 'start' ? t('상태 확인 중') : t('추종 시작')}
      disabled={walk == null || (!walk && (!!pending || !app || !ready))} onPress={() => walk ? send('stop') : setConfirm(true)} />}
    {control === 'stop' && notice}
    {control === 'stop' && <SBtn kind="danger" icon="pause" label={t('추종 중지')} onPress={() => send('stop')} />}
    {control !== 'stop' && pending !== 'start' && notice}
    {confirm && <ConfirmModal title={t('추종 시작')} message={t('로봇이 현재 목표를 따라 움직입니다. 시작할까요?')}
      danger={false} confirmLabel={t('추종 시작')} onConfirm={() => send('start')} onClose={() => setConfirm(false)} />}
  </View>;
}

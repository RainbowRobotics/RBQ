import { View, Text, StyleSheet, useWindowDimensions } from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { useTheme } from '@/theme';
import { notify } from '@/components/DoneToast';
import { Popover } from '@/components/ui/overlays';
import { Toggle, Segmented } from '@/components/ui/controls';
import { railAnchor } from '@/components/control/ToolRail';
import { useVisionToggles, dockScanOn } from '@/store/visionToggles';
import { useViewport } from '@/store/viewport';
import { useRobot } from '@/store/robot';
import { onRobotSwitch, robotSeq } from '@/store/robotSwitch';
import { useFeatureCanFd, useHasProjector, useHasPtz } from '@/store/capability';
import { useTelemetry } from '@/store/telemetry';
import { usePtzStatePoll, usePtzView } from '@/store/ptzState';
import { dayNightKey } from '@/lib/ptzPanel';
import { actions, restErrorText, WEBRTC_RES } from '@/lib/rest';
import { t } from '@/lib/i18n';

function Row({ nm, sub, on, onChange, disabled }: {
  nm: string; sub?: string; on: boolean; onChange: (v: boolean) => void; disabled?: boolean;
}) {
  const { c } = useTheme();
  return (
    <View style={[styles.row, { borderBottomColor: c.line2, opacity: disabled ? 0.45 : 1 }]}>
      <View style={{ flex: 1 }}>
        <Text style={{ color: c.text, fontSize: 11.5, fontWeight: '600' }}>{nm}</Text>
        {!!sub && <Text style={{ color: c.dim, fontSize: 9.5, marginTop: 2 }}>{sub}</Text>}
      </View>
      <Toggle accessibilityLabel={nm} value={on} onChange={disabled ? undefined : onChange} disabled={disabled} />
    </View>
  );
}

const disarmP2g = () => useViewport.getState().setP2g(false);
onRobotSwitch(disarmP2g);
useRobot.subscribe((r, p) => { if (r.ip !== p.ip) disarmP2g(); });

export const tell = async (nm: string, sent: Promise<string>) => {
  const err = await sent;
  if (!err) return;
  notify(`${nm} — ${t(err)}`, 'warn');
  useVisionToggles.setState({ err: '' });
};

export function VisionPopover({ onClose }: { onClose: () => void }) {
  const { c } = useTheme();
  const { height: winH } = useWindowDimensions();
  const hasProjector = useHasProjector();
  const canFd = useFeatureCanFd();
  const oldPdu = useTelemetry((s) => s.pdu?.id === 0);
  const noStealth = canFd ? t('CAN FD 로봇에서는 쓸 수 없습니다') : oldPdu ? t('이 로봇의 전원 보드에서는 쓸 수 없습니다') : '';
  const insets = useSafeAreaInsets();
  const vt = useVisionToggles();
  const ip = useRobot((s) => s.ip);
  const hasPtz = useHasPtz();
  usePtzStatePoll(hasPtz);
  const camDn = usePtzView().state?.dayNight;
  const p2g = useViewport((s) => s.p2g);
  const frontView = useViewport((s) => s.key) === 'front';
  const setP2g = useViewport((s) => s.setP2g);
  const following = useTelemetry((s) => s.robot?.followingRunning === true);
  const toP2g = (v: boolean) => {
    const seq = robotSeq();
    setP2g(v);
    actions.visionPoint2Go(ip, v).catch((e: unknown) => {
      if (robotSeq() === seq && useRobot.getState().ip === ip) setP2g(!v);
      useRobot.getState().pushLog({ ts: '', process: 'App', level: 'ERROR',
        msg: `P2G ${v ? 'ON' : 'OFF'} 실패 — ${restErrorText(e)}` });
    });
  };
  const pos = { ...railAnchor(winH, 'right', insets.right), width: 250 };
  return (
    <Popover onClose={onClose} style={pos}>
      <Text style={styles.head}>{t('비전')}</Text>
      <Row nm="Point to Go" disabled={!frontView || following} on={p2g} onChange={toP2g}
        sub={following ? t('사람 추종 중에는 쓸 수 없습니다') : frontView ? t('전방 영상의 바닥을 탭한 지점으로 이동') : t('전방 카메라 소스에서만 사용')} />
      <Row nm={t('야간 모드')} on={vt.night} onChange={(v) => tell(t('야간 모드'), vt.toNight(ip, v))}
        sub={camDn ? `${t('저조도 촬영')} · ${t('PTZ 카메라 {m}').replace('{m}', t(dayNightKey(camDn)))}` : t('저조도 촬영')} />
      <Row nm={t('스텔스')} disabled={!!noStealth} on={vt.stealth && !noStealth} onChange={(v) => tell(t('스텔스'), vt.toStealth(ip, v))}
        sub={noStealth || t('LED·표시등 소등')} />
      <Row nm="GUIDE" sub={t('주행 가이드선')} on={vt.guide} onChange={(v) => vt.toGuide(ip, v)} />
      <Row nm="FACE" sub={t('얼굴 검출')} on={vt.faceDetect} onChange={(v) => tell('FACE', vt.toFace(ip, v))} />
      <Row nm={t('DOCK 스캔')} disabled={!vt.dockScanAvail} on={dockScanOn(vt)} onChange={(v) => tell(t('DOCK 스캔'), vt.toDockScan(ip, v))}
        sub={vt.dockScanAvail ? t('도킹 마커 탐색') : t('로봇 설정에서 꺼짐')} />
      {hasProjector && <Row nm={t('IR 프로젝터')} sub={t('깊이 카메라 점무늬 투사')}
        on={vt.irProjector} onChange={(v) => tell(t('IR 프로젝터'), vt.toProjector(ip, v))} />}
      <View style={styles.res}>
        <Text style={{ color: c.text, fontSize: 11.5, fontWeight: '600' }}>{t('영상 해상도')}</Text>
        <Segmented options={WEBRTC_RES.map((r, i) => ({ key: String(i), label: `${r.height}p` }))}
          value={String(vt.resIdx)}
          onChange={(v) => { const i = Number(v); tell(t('영상 해상도'), vt.toRes(ip, i, WEBRTC_RES[i].width, WEBRTC_RES[i].height)); }} />
      </View>
    </Popover>
  );
}

const styles = StyleSheet.create({
  head: { color: '#8b96a3', fontSize: 11, fontWeight: '700', marginBottom: 6 },
  row: { flexDirection: 'row', alignItems: 'center', gap: 10, paddingVertical: 6.5, borderBottomWidth: 1 },
  res: { gap: 6, paddingTop: 8 },
});

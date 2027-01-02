import { useEffect, useState } from 'react';
import { useLocalSearchParams, useRouter } from 'expo-router';
import { View, Text, StyleSheet, ScrollView, Pressable } from 'react-native';
import Animated, { FadeIn } from 'react-native-reanimated';
import { useTheme } from '@/theme';
import { Screen } from '@/components/Screen';
import { HubHeader } from '@/components/hub/HubHeader';
import { Icon, type IconName } from '@/components/Icon';
import { Tappable } from '@/components/anim';
import { PowerPanel } from '@/components/panels/PowerPanel';
import { AutoSitPanel } from '@/components/panels/AutoSitPanel';
import { VisionPanel } from '@/components/panels/VisionPanel';
import { RpcPanel } from '@/components/panels/RpcPanel';
import { IniEditorPanel } from '@/components/panels/IniEditorPanel';
import { useTelemetry } from '@/store/telemetry';
import { useRobots, SIM_SERIAL } from '@/store/robots';
import { useNotMine } from '@/lib/spectating';
import { useDevMode, useSettings } from '@/store/settings';
import { CalibPanel } from '@/components/panels/settings/CalibPanel';
import { LegibleText, Desc } from '@/components/panels/settings/common';
import { CheckPanel } from '@/components/panels/settings/CheckPanel';
import { PtzQcPanel } from '@/components/panels/PtzQcPanel';
import { arm, MANI_MOTION, type ManiMotion } from '@/lib/arm';
import { manualCommands, sendArmManual, type createArmHold } from '@/lib/armManual';
import { useArmHold } from '@/hooks/useArmHold';
import { useFeatureArm, useHasArm, useHasPtz } from '@/store/capability';
import { armInitRejectKey, armInitRejectReasons, armInitRejectSummary, armInitRejection } from '@/lib/armInit';
import { armJointDown, armPowerOff } from '@/lib/armAvailability';
import { useSimulatedRobot } from '@/lib/simulatedRobot';
import { useRobot } from '@/store/robot';
import { actions } from '@/lib/rest';
import { PDU_PORT } from '@/lib/robotState';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { notify } from '@/components/DoneToast';
import { usePtzQc } from '@/store/ptzQc';
import { isDemo } from '@/lib/demoFlag';
import { maintenanceTabs, robotCheckSections } from '@/modules/registry';
import { InternetCheckPanel } from '@/components/panels/InternetCheckPanel';
import { t } from '@/lib/i18n';
import { useCompactH, EDGE } from '@/lib/layout';
import { restErrorText } from '@/lib/errorText';

type Sec = string;
type NavItem = { key: Sec; label: string; icon: IconName; dev?: boolean; lv?: 2 | 3; robotLock?: boolean; mod?: boolean };
const SNAV: NavItem[] = [
  { key: 'pwr', label: '전원 / 시스템', icon: 'power', robotLock: true },
  { key: 'sit', label: '자동 앉기', icon: 'sit', robotLock: true },
  { key: 'cal', label: '캘리브레이션', icon: 'anchor' },
  { key: 'chk', label: '로봇 점검', icon: 'pulse' },
  { key: 'ptzqc', label: 'PTZ 점검', icon: 'ptz' },
  { key: 'vision', label: '비전', icon: 'track', dev: true, lv: 2 },
  { key: 'rpc', label: 'R-PC', icon: 'cpu', dev: true, lv: 2 },
  { key: 'ini', label: '설정 파일', icon: 'log', dev: true, lv: 2 },
  { key: 'arm', label: '팔', icon: 'hand', dev: true, lv: 2 },
];
const allNav = (): NavItem[] =>
  [...SNAV, ...maintenanceTabs.map((m) => ({ key: m.key, label: m.label, icon: m.icon, dev: true, lv: m.lv ?? 2, mod: true }))]
    .sort((a, b) => (a.lv ?? 1) - (b.lv ?? 1));

const d2deg = (r: number) => (r * 180) / Math.PI;


const ARM_JOINT_NAMES = ['M0Y', 'M1P', 'M2P', 'M3Y', 'M4P', 'M5Y', 'M6E'];
const ARM_PRESETS: ManiMotion[] = Object.keys(MANI_MOTION) as ManiMotion[];

const refused = (nm: string) => (e: Error) => notify(`${nm} — ${restErrorText(e)}`, 'warn');

function ArmJointCell({ id, hold }: { id: number; hold: ReturnType<typeof createArmHold> }) {
  const { c, fonts, radius } = useTheme();
  const j = useTelemetry((s) => s.robot?.joints?.[id]);
  const simulation = useSimulatedRobot();
  const down = armJointDown(j, useTelemetry((s) => armPowerOff(s.pdu, simulation)));
  const locked = !down && !!j?.locked;
  const rba1 = useFeatureArm() === 'rba1';
  const rejected = down ? null : armInitRejection(j, rba1);
  useEffect(() => { if (!locked) { hold.stop(`${id}/1`); hold.stop(`${id}/-1`); } }, [locked, hold, id]);
  const gripper = id - 12 >= 6;
  const jogBtn = (label: string, sign: -1 | 1) => (
    <Pressable
      disabled={!locked || gripper}
      onPressIn={() => hold.start(`${id}/${sign}`, manualCommands.jointJog(id, sign), manualCommands.jointJog(id, 0))}
      onPressOut={() => hold.stop(`${id}/${sign}`)}
      style={[styles.jog, { backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.sm, opacity: locked && !gripper ? 1 : 0.35 }]}
    >
      <Text style={{ color: c.muted, fontSize: 14, fontWeight: '700' }}>{label}</Text>
    </Pressable>
  );
  const nm = `J${id} ${ARM_JOINT_NAMES[id - 12]}`;
  const send = (lock: boolean) => { arm.jointLock(id, lock).catch(refused(nm)); };
  const [ask, setAsk] = useState(false);
  return (<>
    <Pressable
      disabled={!!down || gripper}
      onPress={() => (locked ? setAsk(true) : send(true))}
      style={[styles.cell, {
        borderRadius: radius.sm,
        backgroundColor: locked ? 'rgba(63,185,80,0.12)' : 'rgba(231,51,28,0.12)',
        borderColor: locked ? 'rgba(63,185,80,0.55)' : 'rgba(255,107,94,0.6)',
      }]}
    >
      <View style={{ flex: 1, minWidth: 0 }}>
        <Text style={{ color: c.text, fontSize: 10.5, fontWeight: '700' }}>
          J{id} {ARM_JOINT_NAMES[id - 12] ?? ''}{' '}
          <Text style={{ color: down || rejected ? c.redTx : locked ? c.greenTx : c.amber, fontSize: 8.5 }}>
            {down === 'off' ? t('전원 꺼짐') : down ? t('응답 없음') : rejected ? `${t('기동 거절')} · ${rejected}` : locked ? t('잠김') : t('풀림')}
          </Text>
        </Text>
        <Text style={{ color: c.muted, fontSize: 11, fontFamily: fonts.mono }}>
          {j ? `${d2deg(j.position).toFixed(1)}°` : '—'}
        </Text>
      </View>
      {jogBtn('−', -1)}
      {jogBtn('+', 1)}
    </Pressable>
    {ask && (
      <ConfirmModal title={t('{j} 잠금을 풀까요?').replace('{j}', nm)} confirmLabel={t('풀기')}
        message={t('이 관절이 힘을 잃어 앞쪽 팔이 내려앉을 수 있습니다 — 팔을 받치고 주변을 비운 뒤 푸세요.')}
        onConfirm={() => { send(false); setAsk(false); }} onClose={() => setAsk(false)} />
    )}
  </>);
}

function ArmBadge({ on, label }: { on: boolean; label: string }) {
  const { c } = useTheme();
  return (
    <View style={{
      paddingHorizontal: 7, paddingVertical: 2, borderRadius: 6, borderWidth: 1,
      borderColor: on ? 'rgba(63,185,80,0.5)' : c.line,
      backgroundColor: on ? 'rgba(63,185,80,0.12)' : 'transparent',
    }}>
      <Text style={{ color: on ? c.greenTx : c.dim, fontSize: 9, fontWeight: '700' }}>{label}</Text>
    </View>
  );
}

function ArmBody() {
  const { c, radius } = useTheme();
  const { hold, error: jogError } = useArmHold(sendArmManual, true);
  const armStat = useTelemetry((s) => s.robot?.armStat);
  const jointCount = useTelemetry((s) => s.robot?.jointCount ?? 12);
  const armJointIds = Array.from({ length: Math.max(0, Math.min(jointCount, 20) - 12) }, (_, i) => 12 + i);
  const pose = armStat?.isReady ? 'READY' : armStat?.isHome ? 'HOME' : armStat?.isStraight ? 'STRAIGHT' : armStat?.isPacking ? 'PACKING' : '—';
  const half = Math.ceil(armJointIds.length / 2);
  const rba1 = useFeatureArm() === 'rba1';
  const rejectKey = useTelemetry((s) => armInitRejectKey(s.robot?.joints, rba1));
  const reject = armInitRejectSummary(armInitRejectReasons(rejectKey), (i) => `J${12 + i}`);
  const simulation = useSimulatedRobot();
  const powerOff = useTelemetry((s) => armPowerOff(s.pdu, simulation));
  const lostKey = useTelemetry((s) => (s.robot?.joints ?? []).slice(12, 18)
    .map((j, i) => (j.connected ? '' : `J${12 + i}`)).filter(Boolean).join('·'));
  const live = !powerOff && !lostKey;
  const ip = useRobot((s) => s.ip);
  const fetAdd = useTelemetry((s) => s.pdu?.fetAdd);
  const [powerAsk, setPowerAsk] = useState<boolean | null>(null);
  const [powerErr, setPowerErr] = useState<string | null>(null);
  const firePower = (on: boolean) => {
    setPowerErr(null);
    actions.pduPower(ip, PDU_PORT.ADD_48V, on)
      .catch((e) => setPowerErr(`${t('팔 전원 요청 실패')}: ${restErrorText(e)}`));
  };
  const initBtn = (label: string, send: () => Promise<unknown>, primary = false) => (
    <Tappable onPress={() => { send().catch(refused(label)); }} style={[styles.action, {
      borderRadius: radius.md,
      backgroundColor: primary ? c.accent : c.elev,
      borderColor: primary ? c.accent : c.line,
    }]}>
      <Text style={{ color: primary ? c.onAccent : c.text, fontSize: 11, fontWeight: '600' }}>{label}</Text>
    </Tappable>
  );
  return (
    <>
      <Text style={{ color: c.text, fontSize: 16, fontWeight: '700', marginBottom: 3 }}>
        {t('🦾 팔 ')}<Text style={{ color: c.dim, fontSize: 10 }}>Manipulator · {t('위험 조작')}</Text>
      </Text>
      <Text style={{ color: c.dim, fontSize: 11, marginBottom: 10, lineHeight: 16 }}>
        {t('팔 초기화·정적 자세·관절 단위 복구. 일반 조작(EE 조그·그리퍼)은 제어 화면의 팔 조작에서.')}
      </Text>
      <View style={{ flexDirection: 'row', gap: 8, alignItems: 'center', marginBottom: 6 }}>
        {initBtn('▶ Auto Start ARM', () => arm.autoReady(), true)}
        {!simulation && (
          <Tappable disabled={fetAdd === undefined} onPress={() => setPowerAsk(!fetAdd)} style={[styles.action, {
            borderRadius: radius.md, opacity: fetAdd === undefined ? 0.4 : 1,
            backgroundColor: fetAdd ? 'rgba(231,51,28,0.10)' : 'rgba(63,185,80,0.10)',
            borderColor: fetAdd ? 'rgba(255,107,94,0.6)' : 'rgba(63,185,80,0.55)',
          }]}>
            <Text style={{ color: fetAdd ? c.redTx : c.greenTx, fontSize: 11, fontWeight: '600' }}>
              {fetAdd ? t('팔 전원 끄기') : t('팔 전원 켜기')}
            </Text>
          </Tappable>
        )}
        {initBtn(t('CAN 체크'), () => arm.canCheck())}
        {initBtn(rba1 ? t('팔 기동') : t('브레이크 해제'), () => arm.brakeRelease())}
        {initBtn(t('제어 시작'), () => arm.controlStart())}
        <Text style={{ color: c.dim, fontSize: 9, flex: 1 }}>{t('순서대로 — 상태 배지가 켜지면 다음 단계')}</Text>
      </View>
      <View style={{ flexDirection: 'row', gap: 5, marginBottom: 10, flexWrap: 'wrap' }}>
        <ArmBadge on={live && !!armStat?.canCheck} label={live && armStat?.canCheck ? 'CAN OK' : 'CAN —'} />
        <ArmBadge on={live && !!armStat?.brakeRelease} label={live && armStat?.brakeRelease ? t('브레이크 해제됨') : t('브레이크 —')} />
        <ArmBadge on={live && !!armStat?.conStart} label={live && armStat?.conStart ? t('제어 중') : t('제어 —')} />
        <ArmBadge on={live && pose !== '—'} label={t('자세: {p}').replace('{p}', live ? pose : '—')} />
      </View>
      {!!powerErr && <Text accessibilityRole="alert" style={{ color: c.redTx, fontSize: 11, marginBottom: 6 }}>{powerErr}</Text>}
      {powerAsk !== null && (
        <ConfirmModal title={powerAsk ? t('팔 전원을 켤까요?') : t('팔 전원을 끌까요?')}
          message={powerAsk ? t('팔·부가장치 전원을 켭니다. 켠 뒤 Auto Start ARM 으로 팔을 기동하세요.')
            : t('팔·부가장치 전원을 끕니다. 팔이 힘을 잃고 내려앉습니다 — 팔을 안전한 자세로 두고 주변을 비운 뒤 끄세요.')}
          confirmLabel={powerAsk ? t('켜기') : t('끄기')} danger={!powerAsk}
          onConfirm={() => { firePower(powerAsk); setPowerAsk(null); }} onClose={() => setPowerAsk(null)} />
      )}
      {(powerOff || !!lostKey) && (
        <View accessibilityRole="alert" style={{ marginBottom: 10, padding: 8, borderRadius: radius.md, borderWidth: 1,
          borderColor: 'rgba(255,107,94,0.6)', backgroundColor: 'rgba(231,51,28,0.12)', gap: 2 }}>
          <Text style={{ color: c.redTx, fontSize: 11, fontWeight: '700' }}>
            {powerOff ? t('팔 전원이 꺼져 있습니다') : t('팔 보드 응답 없음: {j}').replace('{j}', lostKey)}
          </Text>
          <Text style={{ color: c.text, fontSize: 10.5, lineHeight: 15 }}>
            {powerOff ? t('팔 전원 켜기를 누르거나 Auto Start ARM 을 실행하세요.')
              : t('팔 CAN 배선·종단 저항과 팔 전원을 확인하세요.')}
          </Text>
        </View>
      )}
      {!powerOff && !lostKey && reject && (
        <View accessibilityRole="alert" style={{ marginBottom: 10, padding: 8, borderRadius: radius.md, borderWidth: 1,
          borderColor: 'rgba(255,107,94,0.6)', backgroundColor: 'rgba(231,51,28,0.12)', gap: 2 }}>
          <Text style={{ color: c.redTx, fontSize: 11, fontWeight: '700' }}>{t('팔 기동 거절: {j}').replace('{j}', reject.text)}</Text>
          <Text style={{ color: c.text, fontSize: 10.5, lineHeight: 15 }}>{t(reject.hint)}</Text>
        </View>
      )}
      <Text style={{ color: c.dim, fontSize: 11, fontWeight: '700', marginBottom: 6 }}>
        {t('정적 자세 ')}<Text style={{ fontWeight: '500' }}>{t('— GO_MOTION · 첫 사용은 Ready부터')}</Text>
      </Text>
      <View style={{ flexDirection: 'row', gap: 6, marginBottom: 12, flexWrap: 'wrap' }}>
        {ARM_PRESETS.map((p) => (
          <Tappable key={p} onPress={() => { arm.goMotion(p).catch(refused(p)); }}
            style={[styles.action, { height: 28, backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.md }]}>
            <Text style={{ color: c.text, fontSize: 10, fontWeight: '600' }}>{p}</Text>
          </Tappable>
        ))}
      </View>
      <Text style={{ color: c.dim, fontSize: 11, fontWeight: '700', marginBottom: 6 }}>
        {t('자유 관절 ')}<Text style={{ fontWeight: '500' }}>{t('— 중력보상만 남기고 관절 강성을 풀어 손으로 팔을 옮긴다 · 정적 자세를 누르면 빠져나온다')}</Text>
      </Text>
      <View style={{ flexDirection: 'row', gap: 6, marginBottom: 12 }}>
        <Tappable onPress={() => { arm.freeJoint().catch(refused(t('자유 관절 모드'))); }}
          style={[styles.action, { height: 28, backgroundColor: c.elev, borderColor: c.amber, borderRadius: radius.md }]}>
          <Text style={{ color: c.text, fontSize: 10, fontWeight: '600' }}>{t('자유 관절 모드')}</Text>
        </Tappable>
      </View>
      <Text style={{ color: c.dim, fontSize: 11, fontWeight: '700', marginBottom: 6 }}>
        {t('관절 잠금 / 조그 ')}<Text style={{ fontWeight: '500' }}>{t('— 카드 탭=잠금, ± 홀드=조그(잠금 상태에서만) · 자유 관절 모드에서는 정적 자세로 빠져나온 뒤')}</Text>
      </Text>
      {!!jogError && <Text accessibilityRole="alert" style={{ color: c.redTx, fontSize: 11, marginBottom: 6 }}>{t(jogError)}</Text>}
      <View style={{ flexDirection: 'row', gap: 10, alignItems: 'flex-start' }}>
        <View style={{ flex: 1, gap: 5 }}>
          {armJointIds.slice(0, half).map((id) => <ArmJointCell key={id} id={id} hold={hold} />)}
        </View>
        <View style={{ flex: 1, gap: 5 }}>
          {armJointIds.slice(half).map((id) => <ArmJointCell key={id} id={id} hold={hold} />)}
        </View>
      </View>
    </>
  );
}

export default function Maintenance() {
  const { c, radius } = useTheme();
  const devMode = useDevMode();
  const compact = useCompactH();
  const { sec: secParam } = useLocalSearchParams<{ sec?: string }>();
  const router = useRouter();
  const validSec = (v?: string): v is Sec => !!v && allNav().some((s) => s.key === v);
  const [secSel, setSec] = useState<Sec>(validSec(secParam) ? secParam : allNav()[0].key);
  useEffect(() => { if (validSec(secParam)) setSec(secParam); }, [secParam]); // eslint-disable-line react-hooks/exhaustive-deps
  const hasArm = useHasArm();
  const hasPtz = useHasPtz();
  const ptzWatching = usePtzQc((s) => s.watching);
  const accessLevel = useSettings((s) => s.accessLevel);
  const modVisible = useTelemetry((s) => maintenanceTabs.filter((m) => m.visible(s)).map((m) => m.key).join(','));
  const notMine = useNotMine();
  const nav = allNav().filter((s) => (!s.dev || devMode) && (s.key !== 'arm' || hasArm) && (!s.mod || accessLevel >= (s.lv ?? 2))
    && (s.key !== 'ptzqc' || hasPtz || ptzWatching || isDemo())
    && (!maintenanceTabs.some((m) => m.key === s.key) || modVisible.split(',').includes(s.key))
    && (!notMine || s.key === 'chk'));
  const sim = useRobots((s) => s.currentSerial) === SIM_SERIAL;
  const can = (s: NavItem) => !s.robotLock || (!sim && !notMine);
  const sec: Sec = nav.some((s) => s.key === secSel && can(s)) ? secSel : (nav.find(can) ?? nav[0]).key;
  const mod = maintenanceTabs.find((m) => m.key === sec);
  const ModPanel = mod?.Panel;


  const body = (
    <Animated.View key={sec} entering={FadeIn.duration(160)} style={{ flex: 1 }}>
      {sec === 'ini' ? (
        <IniEditorPanel />
      ) : mod?.ownScroll && ModPanel ? (
        <ModPanel />
      ) : sec === 'ptzqc' ? (
        <PtzQcPanel />
      ) : (
        <ScrollView showsVerticalScrollIndicator={false}>
          {ModPanel ? <ModPanel /> : sec === 'cal' ? <CalibPanel /> : sec === 'chk' ? (
            <>
              {!notMine && <CheckPanel />}
              {notMine && robotCheckSections.length === 0 && <Desc>{t('다른 사람이 조종하는 중이라 시작할 수 없습니다(관전 중)')}</Desc>}
              <View style={{ height: notMine ? 0 : 28 }} />
              <InternetCheckPanel />
              {robotCheckSections.map((Sec, i) => (
                <View key={i}>
                  <View style={{ height: notMine && i === 0 ? 0 : 28 }} />
                  <Sec />
                </View>
              ))}
            </>
          ) : sec === 'arm' ? <ArmBody /> : sec === 'vision' ? <VisionPanel /> : sec === 'rpc' ? <RpcPanel /> : sec === 'sit' ? (
            <LegibleText.Provider value><AutoSitPanel /></LegibleText.Provider>
          ) : (
            <LegibleText.Provider value><PowerPanel /></LegibleText.Provider>
          )}
        </ScrollView>
      )}
    </Animated.View>
  );

  return (
    <Screen>
      <HubHeader title={t('정비')} subtitle={t(allNav().find((s) => s.key === sec)!.label)} />
      <View style={styles.tabs}>
        {nav.map((s) => {
          const on = s.key === sec;
          return (
            <Tappable key={s.key} onPress={can(s) ? () => { setSec(s.key); router.setParams({ sec: s.key }); } : undefined} disabled={!can(s)}
              accessibilityLabel={t(s.label) + (s.lv ? ` (Lv${s.lv})` : '')}
              style={[styles.tab, { backgroundColor: on ? 'rgba(77,156,245,0.18)' : c.glass, borderColor: on ? 'rgba(77,156,245,0.6)' : c.glassLine, borderRadius: radius.md, opacity: can(s) ? 1 : 0.45 }]}>
              <Icon name={s.icon} size={15} color={on ? c.accent2 : c.muted} />
              {!compact && <Text style={{ color: on ? c.text : c.muted, fontSize: 12.5, fontWeight: '600' }}>{t(s.label)}</Text>}
              {s.lv ? (
                <View style={[styles.lvTag, { borderColor: on ? 'rgba(77,156,245,0.6)' : c.glassLine, backgroundColor: on ? 'rgba(77,156,245,0.12)' : c.elev }]}>
                  <Text style={{ color: on ? c.accent2 : c.muted, fontSize: 9, fontWeight: '700', letterSpacing: 0.3 }}>Lv{s.lv}</Text>
                </View>
              ) : null}
            </Tappable>
          );
        })}
      </View>
      <View style={[styles.panel, { backgroundColor: c.glassHi, borderColor: c.glassLine, borderRadius: radius.lg }, compact && { paddingHorizontal: 14, paddingVertical: 10 }]}>{body}</View>
    </Screen>
  );
}

const styles = StyleSheet.create({
  tabs: { flexDirection: 'row', gap: 8, paddingHorizontal: EDGE, paddingBottom: 8, flexWrap: 'wrap' },
  lvTag: { height: 16, paddingHorizontal: 5, marginLeft: -2, borderWidth: 1, borderRadius: 4, alignItems: 'center', justifyContent: 'center' },
  tab: { height: 36, paddingHorizontal: 14, borderWidth: 1, flexDirection: 'row', alignItems: 'center', gap: 8 },
  panel: { flex: 1, marginHorizontal: EDGE, marginBottom: EDGE, borderWidth: 1, paddingHorizontal: 22, paddingVertical: 16, overflow: 'hidden' },
  wrap: { flex: 1, flexDirection: 'row', padding: 15, gap: 14 },
  snav: { width: 190, borderWidth: 1, borderRadius: 14, padding: 8, gap: 3 },
  snavItem: { flexDirection: 'row', alignItems: 'center', gap: 11, padding: 11, borderRadius: 9 },
  sbody: { flex: 1, borderWidth: 1, borderRadius: 14, paddingHorizontal: 22, paddingVertical: 18 },
  action: { flexDirection: 'row', alignItems: 'center', gap: 6, height: 34, paddingHorizontal: 14, borderWidth: 1 },
  cell: { flexDirection: 'row', alignItems: 'center', gap: 6, paddingHorizontal: 8, paddingVertical: 6, borderWidth: 1 },
  jog: { width: 26, height: 26, borderWidth: 1, alignItems: 'center', justifyContent: 'center' },
});

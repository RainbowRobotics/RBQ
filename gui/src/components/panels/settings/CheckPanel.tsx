import { useEffect, useState } from 'react';
import { View, Text, StyleSheet } from 'react-native';
import { useTheme } from '@/theme';
import { Tappable } from '@/components/anim';
import { Icon } from '@/components/Icon';
import { Tooltip } from '@/rb/components/common/Tooltip';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { CalibFixButton } from '@/components/CalibFixButton';
import { notify } from '@/components/DoneToast';
import { AccCalibModal } from '@/components/AccCalibModal';
import { GyroBiasModal, GyroCalibHint } from '@/components/GyroBiasModal';
import { ImuNullModal } from '@/components/ImuNullModal';
import { ImuLevelHint } from '@/components/BubbleLevel';
import { SitRobotHint } from '@/components/SitRobotHint';
import { useTelemetry } from '@/store/telemetry';
import { useRobot } from '@/store/robot';
import { useFeatureWheel } from '@/store/capability';
import { rest } from '@/lib/rest';
import { connection } from '@/lib/connection';
import { PROGRAM, QUADWALK_CMD } from '@/lib/robotState';
import { GAIT_CHECK, type JointCommCheckInfo, type DqCheckInfo } from '@/types/robot';
import { LEG_INFO } from '@/lib/legHomeCalib';
import { LegHomeSetFlow } from '@/components/LegHomeCalibration';
import { VisualCheckModal } from '@/components/VisualCheckModal';
import { CameraBasicCheckModal, DepthOnChipModal, DepthExtrinsicModal, UxTables, SimFakeNote } from '@/components/CameraCheckModals';
import { useCameraCheck, startCameraCheck, clearCameraCheck, loadWhileShown, useDepthCheck, startDepthCheck, loadDepthCheck, useUserExtrinsic, startUserExtrinsic, loadUserExtrinsic } from '@/lib/cameraCheck';
import {
  worstVerdict, verdictLabel, reasonText, usbNote, usbLabel, failText, cameraName, statusCell, projCell, fpsCell,
  STREAM_KEYS, depthVerdict, depthNow, occCell, type CellTone,
} from '@/lib/cameraCheckView';
import type { CameraCheck, CameraCheckReason, CameraCheckVerdict, DepthCheck } from '@/lib/rest';
import { ZmpCalibModal } from '@/components/ZmpCalibModal';
import {
  useSitImuCalibGuard, sitImuCalibAllowed, useCalibGuard, calibAllowed, commissioning, type CalibGuard,
  useZmpCalibGuard, zmpCalibAllowed, useLegHomeGuard,
} from '@/lib/commissioning';
import {
  useSampleAverage, pickImuStill, pickLevel, IMU_STILL_MS, LEVEL_MS,
  ACC_NORM_MIN, ACC_NORM_MAX, GYRO_BIAS_MAX_DPS, LEVEL_MAX_DEG, type SampleState,
} from '@/lib/gaitCheck';
import type { ConfirmReq } from '@/components/panels/PowerPanel';
import { H2, Desc, LegibleText } from './common';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';
import {
  useRobotCheckJob, beginRun, runView, RUN_STAGES, commBad, DRIFT_FB_WARN_CM, DRIFT_LR_WARN_CM,
  type RunKey, type RunInfoOf,
} from '@/store/robotCheck';

type Verdict = 'wait' | 'measuring' | 'ok' | 'warn' | 'bad' | 'info' | 'fail';

const CAMERA_STAGES = [
  { title: '카메라 시야 · FPS', rx: '카메라 실시간 화면', modal: 'basic',
    measure: '측정 — 카메라 6개의 상태와 FPS 를 10초 동안 실시간으로 봅니다',
    judge: '판정 — 프레임이 자주 끊기면(목표의 70% 아래가 3번 이상이거나 연달아 2번) 점검이 필요합니다' },
  { title: 'depth 카메라 품질', rx: 'On-chip 캘리브레이션', modal: 'onchip',
    measure: '측정 — 하단 depth 카메라마다 depth 품질 수치를 잽니다',
    judge: '판정 — subpixel RMS 가 기준보다 크면 On-chip 캘리브레이션을 권장합니다' },
  { title: 'depth 카메라 위치 정합', rx: '하단 depth 카메라 위치 보정', modal: 'extrinsic',
    measure: '측정 — 하단 depth 카메라마다 기준 면 대비 roll · pitch · z 를 잽니다. 보드 위에서는 이웃 카메라 대비 x · y · yaw 도 잽니다',
    judge: '판정 — 한 축이라도 기준을 넘으면 위치 보정을 권장합니다' },
] as const;

const calibReq = (nm: string, msg: string, extra: React.ReactNode, allowed: () => boolean, fire: () => void): ConfirmReq =>
  ({ title: t('보정을 실행할까요?'), message: `${nm} — ${msg}`, confirmLabel: t('실행'), danger: true,
     run: () => { if (allowed()) fire(); }, extra });

export function CheckPanel() {
  const { c } = useTheme();
  const wheel = useFeatureWheel();
  const [confirmReq, setConfirmReq] = useState<ConfirmReq | null>(null);
  useRobotCheckJob.useScreen();
  useCameraCheck.useScreen();
  return (
    <>
      <LegibleText.Provider value>
        <H2>{t('보행 점검 ')}<Text style={{ color: c.muted, fontSize: 11 }}>Gait Check</Text></H2>
        <Desc>{t('앉은 로봇에서 시작해 서고, 제자리 걸음까지 순서대로 점검합니다. 단계마다 측정한 뒤 이상이 있으면 그 자리에서 보정하고 다음으로 갑니다.')}</Desc>
        <View style={styles.stages}>
          <ImuStage request={setConfirmReq} />
          <DqStage request={setConfirmReq} />
          <LevelStage request={setConfirmReq} />
          <CommStage request={setConfirmReq} />
          {wheel ? <DriftOffStage /> : <DriftStage request={setConfirmReq} />}
        </View>

        <View style={{ height: 28 }} />
        <H2>{t('카메라 점검 ')}<Text style={{ color: c.muted, fontSize: 11 }}>Camera Check</Text></H2>
        <Desc>{t('카메라 시야와 FPS, 하단 depth 카메라의 품질과 위치를 점검합니다. 보정 버튼은 캘리브레이션 탭과 같습니다.')}</Desc>
        <View style={styles.stages}>
          {CAMERA_STAGES.map((s, i) => s.modal === 'basic'
            ? <CameraBasicStage key={s.modal} no={i + 1} stage={s} />
            : s.modal === 'onchip'
              ? <CameraDepthStage key={s.modal} no={i + 1} stage={s} />
              : <CameraUserExtrinsicStage key={s.modal} no={i + 1} stage={s} />)}
        </View>
      </LegibleText.Provider>
      {confirmReq && (
        <ConfirmModal title={confirmReq.title} message={confirmReq.message} confirmLabel={confirmReq.confirmLabel}
          danger={confirmReq.danger} skipKey={confirmReq.skipKey}
          onConfirm={() => { confirmReq.run(); setConfirmReq(null); }} onClose={() => setConfirmReq(null)}>
          {confirmReq.extra}
        </ConfirmModal>
      )}
    </>
  );
}

function ImuStage({ request }: { request: (r: ConfirmReq) => void }) {
  const guard = useSitImuCalibGuard();
  const { state, start } = useSampleAverage(IMU_STILL_MS, pickImuStill);
  const [accOpen, setAccOpen] = useState(false);
  const [gyroOpen, setGyroOpen] = useState(false);
  const m = state.phase === 'done' ? state.mean : null;
  const accNorm = m ? m[0] : 0;
  const gyroDps = m ? m.slice(1).map(Math.abs) : [];
  const accOk = accNorm >= ACC_NORM_MIN && accNorm <= ACC_NORM_MAX;
  const gyroOk = gyroDps.every((v) => v < GYRO_BIAS_MAX_DPS);
  const f2 = (v: number) => v.toFixed(2);
  return (
    <>
      <StageCard no={1} title={t('앉음 · IMU')} verdict={verdictOf(state, accOk && gyroOk)} active
        cond={<GuardLine guard={guard} ok={t('앉음 · IMU 연결됨 — 측정할 수 있습니다')} />}>
        <View style={styles.cells}>
          <Cell label={t('중력 크기')} value={m ? `${f2(accNorm)} m/s²` : '—'}
            basis={t('기준 {a} ~ {b}').replace('{a}', String(ACC_NORM_MIN)).replace('{b}', String(ACC_NORM_MAX))}
            tone={m ? (accOk ? 'ok' : 'warn') : undefined} />
          <Cell label={t('자이로 편차 x · y · z')} value={m ? `${gyroDps.map(f2).join(' · ')} °/s` : '—'}
            basis={t('기준 {v} °/s 미만').replace('{v}', String(GYRO_BIAS_MAX_DPS))}
            tone={m ? (gyroOk ? 'ok' : 'warn') : undefined} />
        </View>
        <View style={styles.foot}>
          {guard.blocked && guard.fix && <CalibFixButton fix={guard.fix} />}
          <RunButton label={measureLabel(state)} disabled={guard.blocked || state.phase === 'measuring'} onPress={start} />
          <RxButton label={t('가속도계 보정')} enabled={!guard.blocked}
            onPress={() => request(calibReq(t('가속도계 보정 (ACC)'),
              t('로봇이 앉은 상태에서만 실행할 수 있습니다. 2초 동안 중력 크기를 평균 내 보정값을 저장합니다 — 그동안 로봇을 건드리지 마세요.'),
              <SitRobotHint />, sitImuCalibAllowed, () => setAccOpen(true)))} />
          <RxButton label={t('자이로 바이어스 보정')} enabled={!guard.blocked}
            onPress={() => request(calibReq(t('자이로 바이어스 보정'),
              t('로봇이 앉은 상태에서만 실행할 수 있습니다. 실행하면 IMU 를 리셋하고 값이 자리 잡기를 기다린 뒤 자이로 값을 다시 측정합니다.'),
              <GyroCalibHint />, sitImuCalibAllowed, () => setGyroOpen(true)))} />
          <FootNote state={state} text={t('3초 평균 · 기준을 벗어나면 주의로 표시합니다')} />
        </View>
      </StageCard>
      {accOpen && <AccCalibModal onClose={() => setAccOpen(false)} />}
      {gyroOpen && <GyroBiasModal onClose={() => setGyroOpen(false)} />}
    </>
  );
}

const JOINT_NAMES = ['롤', '피치', '무릎'];
const WHEEL_BASE = 12;
const legCols = (li: number, wheel: boolean): [string, number][] => [
  ...JOINT_NAMES.map((jn, ji): [string, number] => [jn, li * 3 + ji]),
  ...(wheel ? [['바퀴', WHEEL_BASE + li] as [string, number]] : []),
];
const jointLabel = (j: number) => j >= WHEEL_BASE
  ? `${LEG_INFO[j - WHEEL_BASE]?.name ?? ''} ${t('바퀴')}`
  : `${LEG_INFO[Math.floor(j / 3)]?.name ?? ''} ${t(JOINT_NAMES[j % 3])}`;
const DQ_PHASES = ['U', 'V', 'W'];
function DqStage({ request }: { request: (r: ConfirmReq) => void }) {
  const { c } = useTheme();
  const ip = useRobot((s) => s.ip);
  const wheel = useFeatureWheel();
  const guard = useStandGuard();
  const run = useRobotRun('dq');
  const r: DqCheckInfo | undefined = run.cur ?? run.shown;
  const measured = (i: number) => !!r && r.result[i] != null && r.result[i] !== 3;
  const jointTone = (i: number): 'ok' | 'warn' | 'bad' | undefined =>
    !r ? undefined : r.result[i] === 0 ? 'ok' : r.result[i] === 4 ? 'warn' : r.result[i] === 1 ? 'bad' : undefined;
  const tones = LEG_INFO.flatMap((_, li) => legCols(li, wheel).map(([, i]) => jointTone(i)));
  const kept = (i: number): { s: number; v: number }[] => {
    if (!r) return [];
    const errs = [0, 1, 2].map((s) => r.step_err_deg[s][i]);
    let worst = 0;
    for (let s = 1; s < 3; s++) if (Math.abs(errs[s]) > Math.abs(errs[worst])) worst = s;
    return [0, 1, 2].filter((s) => s !== worst).map((s) => ({ s, v: errs[s] }));
  };
  const verdict: Verdict = run.running ? 'measuring' : run.failed ? 'fail'
    : run.done ? (tones.some((x) => x === 'bad') ? 'bad' : tones.some((x) => x === 'warn') ? 'warn' : 'ok') : 'wait';

  const send = (ch: number) => rest.commandStruct(ip, PROGRAM.QuadWalk, QUADWALK_CMD.DQ_CHECK, { char: [ch] });
  const answer = (ch: number) => send(ch).catch((e) => notify(`${t('모터 캘리브레이션 상태')} — ${restErrorText(e)}`, 'warn'));
  const confirmStart = () => request({
    title: t('모터 캘리브레이션 상태를 측정할까요?'),
    message: t('서 있는 로봇이 한 다리씩 들어 관절마다 힘을 빼고 회전자를 세 번 살짝 붙잡아 잽니다(다리당 약 20초, 전체 약 1분 30초). 주변 1 m 를 비우고 로봇을 건드리지 마세요. 끝나면 로봇이 스스로 다시 섭니다.'),
    confirmLabel: t('측정'), danger: true,
    run: () => { if (standAllowed()) run.begin(() => send(0)); },
  });
  const deg = (v: number) => `${v >= 0 ? '+' : ''}${v.toFixed(1)}°`;
  const failText = run.refused ? run.refused
    : run.noReply ? (run.cur ? t('로봇이 응답하지 않습니다 — 연결을 확인하세요') : t('로봇이 응답하지 않습니다 — 로봇 소프트웨어가 이 점검을 지원하는지 확인하세요'))
    : run.cur?.reason === 1 ? t('서 있는 상태에서만 측정할 수 있습니다')
    : run.cur?.reason === 2 ? t('다른 다리 동작이 진행 중입니다 — 끝난 뒤 다시 측정하세요')
    : run.cur?.reason === 4 ? t('모터 보드가 거부했거나 응답하지 않아 중단했습니다 — 모터 펌웨어가 이 측정을 지원하는지 확인하세요')
    : t('중지되었습니다 — 다시 측정하세요');
  const legName = run.cur && run.cur.leg >= 0 ? LEG_INFO[run.cur.leg]?.name : undefined;
  const phaseText = legName
    ? t('{leg} 다리 측정 중 {p}%').replace('{leg}', legName).replace('{p}', String(run.cur?.percent ?? 0))
    : t('자세 잡는 중');
  const note = run.failed ? failText
    : t('값은 전기각(모터 한 극 쌍 기준) · U·V·W 중 가장 어긋난 값을 빼고 남은 두 값으로 판정 · 둘 다 ±{v}° 안이면 정상, 하나만 벗어나면 주의, 둘 다 벗어나면 불량').replace('{v}', String(r?.limit_deg ?? 6));
  const ask = run.running && run.cur && run.cur.ask_joint >= 0 ? run.cur : undefined;
  const askName = ask ? jointLabel(ask.ask_joint) : '';
  const askVals = ask ? kept(ask.ask_joint).map((k) => `${DQ_PHASES[k.s]} ${deg(k.v)}`).join(' · ') : '';
  const askResult = ask ? ask.result[ask.ask_joint] : 3;
  const askVerdict = askResult === 0 ? t('정상') : askResult === 4 ? t('주의') : t('불량');
  const askOk = !!ask?.ask_aligned && askResult === 0;
  return (
    <>
    <StageCard no={2} title={t('모터 캘리브레이션 상태')} verdict={verdict} active
      cond={run.running ? <Text style={{ color: c.accent2, fontSize: 12 }}>{phaseText}</Text>
        : <GuardLine guard={guard} ok={t('서 있음 — 측정할 수 있습니다')} />}>
      <Text style={{ color: c.muted, fontSize: 12, lineHeight: 16 }}>
        {t('서 있는 로봇이 한 다리씩 들어 무릎·피치·롤 차례로 힘을 빼고, 회전자를 세 상(U·V·W)에 붙잡아 저장된 모터 캘리브레이션 기준과 얼마나 어긋났는지 잽니다. 저장된 값은 바뀌지 않습니다.')}
        {wheel ? ` ${t('휠 로봇은 롤 다음에 바퀴 모터도 잽니다(CAN FD 로봇만).')}` : ''}
      </Text>
      <View style={{ gap: 6 }}>
        {LEG_INFO.map((leg, li) => (
          <View key={leg.name} style={[styles.cells, { alignItems: 'center' }]}>
            <Text style={{ color: c.text, fontSize: 12, fontWeight: '700', width: 30 }}>{leg.name}</Text>
            {legCols(li, wheel).map(([jn, i]) => {
              const steps = r && measured(i) ? r.step_result.map((st, s) =>
                `${DQ_PHASES[s]} ${st[i] <= 1 ? deg(r.step_err_deg[s][i]) : st[i] === 2 ? t('거부') : t('무응답')}`) : [];
              return (
                <Cell key={jn} label={t(jn)} value={measured(i) ? kept(i).map((k) => deg(k.v)).join(' · ') : '—'}
                  basis={steps.join(' · ')} tone={jointTone(i)} />
              );
            })}
          </View>
        ))}
      </View>
      {run.running && <ProgressLine percent={run.cur?.percent ?? 0} />}
      <View style={styles.foot}>
        {!run.running && guard.blocked && guard.fix && <CalibFixButton fix={guard.fix} />}
        {run.running
          ? <RunButton label={t('중지')} disabled={false} onPress={() => answer(4)} />
          : <RunButton label={t('캘리브레이션 시작')} disabled={guard.blocked} onPress={confirmStart} />}
        <RxButton label={t('모터 캘리브레이션')} enabled={false} onPress={() => {}} />
        <Text style={{ color: run.failed ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>{note}</Text>
      </View>
    </StageCard>
    {ask && askOk && (
      <ConfirmModal
        title={t('{joint} 조인트 모터 DQ 체크 성공').replace('{joint}', askName)}
        message={t('{vals} (기준 ±{v}°). 다시 캘리브레이션한 뒤 잰 값이 모두 기준 안입니다. {n}초 안에 고르지 않으면 다음 관절로 넘어갑니다.')
          .replace('{vals}', askVals).replace('{v}', String(ask.limit_deg)).replace('{n}', String(ask.ask_left))}
        confirmLabel={t('다음 관절')} cancelLabel={t('다시 캘리브레이션')} danger={false}
        onConfirm={() => answer(2)} onCancel={() => answer(1)} onClose={() => answer(2)} />
    )}
    {ask && !askOk && (
      <ConfirmModal
        title={ask.ask_aligned
          ? t('{joint} 조인트 캘리브레이션 뒤 재측정 결과: {verdict}').replace('{joint}', askName).replace('{verdict}', askVerdict)
          : t('{joint} 조인트 전기각 에러 판정입니다. 다시 캘리브레이션 하시겠습니까?').replace('{joint}', askName)}
        message={(ask.ask_aligned
          ? t('{vals} (기준 ±{v}°). 다음 관절로 넘어갈까요, 다시 캘리브레이션할까요? {n}초 안에 고르지 않으면 다음 관절로 넘어갑니다.')
          : t('{vals} (기준 ±{v}°). 로봇이 이 자세로 기다립니다. {n}초 안에 고르지 않으면 캘리브레이션하지 않고 다음 관절로 넘어갑니다.'))
          .replace('{vals}', askVals).replace('{v}', String(ask.limit_deg)).replace('{n}', String(ask.ask_left))}
        confirmLabel={t('다시 캘리브레이션')} cancelLabel={ask.ask_aligned ? t('다음 관절') : t('건너뛰기')} danger
        onConfirm={() => answer(1)} onClose={() => answer(2)} />
    )}
    </>
  );
}

const standFix = (robot: { gaitId: number; conStart?: boolean } | null | undefined) =>
  (robot?.gaitId === -1 && !robot.conStart ? 'autostart' : 'stand') as 'autostart' | 'stand';

function useStandGuard(): CalibGuard {
  const calib = useCalibGuard();
  const robot = useTelemetry((s) => s.robot);
  if (calib.blocked || robot?.isStanding) return calib;
  return { blocked: true, reason: t('앉아 있음 — 세운 뒤 측정하세요'), fix: standFix(robot) };
}

function LevelStage({ request }: { request: (r: ConfirmReq) => void }) {
  const { c } = useTheme();
  const guard = useStandGuard();
  const { state, start } = useSampleAverage(LEVEL_MS, pickLevel);
  const [imuOpen, setImuOpen] = useState(false);
  const m = state.phase === 'done' ? state.mean : null;
  const rollOk = !!m && Math.abs(m[0]) <= LEVEL_MAX_DEG;
  const pitchOk = !!m && Math.abs(m[1]) <= LEVEL_MAX_DEG;
  const deg = (v: number) => `${v >= 0 ? '+' : ''}${v.toFixed(2)}°`;
  const basis = t('기준 ±{v}°').replace('{v}', String(LEVEL_MAX_DEG));
  return (
    <>
      <StageCard no={3} title={t('서기 · 수평')} verdict={verdictOf(state, rollOk && pitchOk)} active
        cond={<GuardLine guard={guard} ok={t('서 있음 — 측정할 수 있습니다')} />}>
        <Text style={{ color: c.muted, fontSize: 12, lineHeight: 16 }}>
          {t('몸통 위에 물방울 수평계를 올리고, 기포가 중심에 오도록 손으로 몸통 각도를 직접 맞춘 뒤 측정하세요. 이때 롤·피치가 0°가 아니면 IMU 영점이 틀어진 것입니다.')}
        </Text>
        <View style={styles.cells}>
          <Cell label="Roll" value={m ? deg(m[0]) : '—'} basis={basis} tone={m ? (rollOk ? 'ok' : 'warn') : undefined} />
          <Cell label="Pitch" value={m ? deg(m[1]) : '—'} basis={basis} tone={m ? (pitchOk ? 'ok' : 'warn') : undefined} />
        </View>
        <View style={styles.foot}>
          {guard.blocked && guard.fix && <CalibFixButton fix={guard.fix} />}
          <RunButton label={measureLabel(state)} disabled={guard.blocked || state.phase === 'measuring'} onPress={start} />
          <RxButton label={t('IMU 롤/피치 영점')} enabled={!guard.blocked}
            onPress={() => {
              commissioning.standIfStanding();
              request(calibReq(t('IMU 롤/피치 영점'),
                t('지금 자세가 수평 기준이 됩니다. 기울어진 상태로 실행하면 이후 제어가 전부 틀어집니다.'),
                <ImuLevelHint />, calibAllowed, () => setImuOpen(true)));
            }} />
          <FootNote state={state} text={t('2초 평균 · ±0.3°를 넘으면 주의로 표시합니다')} />
        </View>
      </StageCard>
      {imuOpen && <ImuNullModal onClose={() => setImuOpen(false)} />}
    </>
  );
}

function useRobotRun<K extends RunKey>(key: K) {
  const info = useRobot((s) => RUN_STAGES[key].pick(s.robot)) as RunInfoOf[K] | undefined;
  const mark = useRobotCheckJob((s) => s[key]);
  return { ...runView(key, mark, info), begin: (send: () => Promise<unknown>) => beginRun(key, send) };
}

const standAllowed = () => calibAllowed() && !!useTelemetry.getState().robot?.isStanding;

const COMM_AMP_DEG = 30;
const LEG_READ_ORDER = [2, 3, 0, 1];
function CommStage({ request }: { request: (r: ConfirmReq) => void }) {
  const { c } = useTheme();
  const ip = useRobot((s) => s.ip);
  const wheel = useFeatureWheel();
  const guard = useStandGuard();
  const run = useRobotRun('comm');
  const r: JointCommCheckInfo | undefined = run.shown;
  const jointBad = (i: number) => commBad(r, i);
  const allOk = !!r && r.measured && r.rx_hz_min.every((_, i) => !jointBad(i));
  const legJoints = (li: number) => legCols(li, (r?.rx_hz_min.length ?? 0) > WHEEL_BASE).map(([, i]) => i);
  const badLegs = LEG_READ_ORDER.filter((li) => legJoints(li).some((i) => jointBad(i)))
    .map((li) => t(LEG_INFO[li].label));
  const verdict: Verdict = run.running ? 'measuring' : run.failed ? 'fail'
    : run.done ? (!r?.measured ? 'info' : allOk ? 'ok' : 'warn') : 'wait';

  const ask = () => request({
    title: t('관절 통신 점검을 시작할까요?'),
    message: t('서 있는 채 몸통을 좌우로 최대 {a}° 비틀기를 2초 주기로 5번(약 10초) 합니다. 다리 주변을 비우세요. 점검 중에는 조이스틱 입력이 무시됩니다.').replace('{a}', String(COMM_AMP_DEG)),
    confirmLabel: t('시작'), danger: true,
    run: () => { if (standAllowed()) run.begin(() => rest.commandStruct(ip, PROGRAM.QuadWalk, QUADWALK_CMD.JOINT_COMM_CHECK, { float: [COMM_AMP_DEG] })); },
  });
  const failText = run.refused ? run.refused
    : run.noReply ? (run.cur ? t('로봇이 응답하지 않습니다 — 연결을 확인하세요') : t('로봇이 응답하지 않습니다 — 로봇 소프트웨어가 이 점검을 지원하는지 확인하세요'))
    : run.cur?.reason === 1 ? t('서 있는 상태(모델 보행)에서만 시작할 수 있습니다')
    : run.cur?.reason === 2 ? t('로봇이 움직이고 있어 시작하지 않았습니다 — 멈춘 뒤 다시 측정하세요')
    : t('중지되었습니다 — 다시 측정하세요');
  const verdictNote: { text: string; ok: boolean } | null = !r || !r.measured || run.running || run.failed ? null
    : badLegs.length ? { ok: false, text: t('로봇 몸통과 [{legs}] 다리 모듈 사이의 배선을 점검하세요').replace('{legs}', badLegs.join(', ')) }
    : { ok: true, text: t('정상입니다') };
  const note = run.failed ? failText
    : r && !r.measured ? t('이 로봇(시뮬 등)은 CAN 통신 계측이 없어 판정하지 않습니다')
    : t('관절별 최저 수신 주파수와 최대 수신 간격을 봅니다 — Motion 의 CAN 경고와 같은 기준');
  const mch = r?.measured ? r.motor_ch : undefined;
  const channels = mch && r?.ch_err_frames && r.ch_warning && r.ch_passive && r.ch_bus_off ? [...new Set(mch)].sort((a, b) => a - b) : [];
  const chLegs = (ch: number) => LEG_INFO.filter((_, li) => legJoints(li).some((i) => mch![i] === ch)).map((l) => l.name).join(' · ');
  const criteria = r?.measured
    ? ` ${t('기준: 수신 {hz} Hz 이상 · 수신 간격 {ms} ms 이하')
        .replace('{hz}', String(Math.round(r.hz_warn))).replace('{ms}', String(r.gap_warn_ms))}`
    : '';
  return (
    <StageCard no={4} title={t('관절 통신 상태')} verdict={verdict} active
      cond={run.running ? <Text style={{ color: c.accent2, fontSize: 12 }}>{t('트위스트 중 {p}%').replace('{p}', String(run.cur?.percent ?? 0))}</Text>
        : <GuardLine guard={guard} ok={t('서 있음 — 측정할 수 있습니다')} />}>
      <Text style={{ color: c.muted, fontSize: 12, lineHeight: 16 }}>
        {t('서 있는 채 몸통을 좌우로 크게 비트는 동안 CAN 통신을 봅니다. 모터별은 빠진 프레임 수와 최저 수신 주파수 · 최대 수신 간격, 채널별은 CAN 채널이 상태 변화를 알린 횟수입니다.')}
        {criteria}
      </Text>
      <View style={{ gap: 6 }}>
        {channels.length > 0 && <Text style={{ color: c.muted, fontSize: 12, fontWeight: '700' }}>{t('모터별')}</Text>}
        {LEG_INFO.map((leg, li) => (
          <View key={leg.name} style={[styles.cells, { alignItems: 'center' }]}>
            <Text style={{ color: c.text, fontSize: 12, fontWeight: '700', width: 30 }}>{leg.name}</Text>
            {legCols(li, wheel).map(([jn, i]) => {
              const has = !!r && r.measured && r.rx_hz_min[i] != null;
              const missed = r?.missed?.[i];
              return (
                <Cell key={jn} label={t(jn)}
                  value={has ? (missed == null ? '—' : t('누락 {n}').replace('{n}', String(missed))) : '—'}
                  basis={has ? t('최저 {hz} Hz · 최대 {ms} ms').replace('{hz}', String(Math.round(r!.rx_hz_min[i])))
                    .replace('{ms}', r!.gap_max_ms[i].toFixed(1)) : ''}
                  tone={has ? (jointBad(i) ? 'warn' : missed === 0 ? 'ok' : undefined) : undefined} />
              );
            })}
          </View>
        ))}
        {channels.length > 0 && <Text style={{ color: c.muted, fontSize: 12, fontWeight: '700', marginTop: 4 }}>{t('채널별')}</Text>}
        {channels.map((ch) => {
          const cell = (label: string, n: number, basis = '') =>
            <Cell label={label} value={String(n)} basis={basis} tone={n === 0 ? 'ok' : undefined} />;
          return (
            <View key={ch} style={[styles.cells, { alignItems: 'center' }]}>
              <View style={{ width: 70 }}>
                <Text style={{ color: c.text, fontSize: 12, fontWeight: '700' }}>CH{ch}</Text>
                <Text style={{ color: c.muted, fontSize: 10.5 }}>{chLegs(ch)}</Text>
              </View>
              {cell(t('에러 프레임'), r!.ch_err_frames![ch], t('상태 변화 알림 수'))}
              {cell('error-warning', r!.ch_warning![ch])}
              {cell('error-passive', r!.ch_passive![ch])}
              {cell('bus-off', r!.ch_bus_off![ch])}
            </View>
          );
        })}
      </View>
      {run.running && <ProgressLine percent={run.cur?.percent ?? 0} />}
      <View style={styles.foot}>
        {!run.running && guard.blocked && guard.fix && <CalibFixButton fix={guard.fix} />}
        {run.running
          ? <RunButton label={t('중지')} disabled={false} onPress={() => connection.sendMotion('stand')} />
          : <RunButton label={t('측정')} disabled={guard.blocked} onPress={ask} />}
        {verdictNote
          ? <Text style={{ color: verdictNote.ok ? c.greenTx : c.amberTx, fontSize: 13, fontWeight: '700', flex: 1, minWidth: 160 }}>
              {verdictNote.ok ? '✓ ' : '⚠ '}{verdictNote.text}</Text>
          : <Text style={{ color: run.failed ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>{note}</Text>}
      </View>
    </StageCard>
  );
}

const DRIFT_SEC = 10;
function DriftOffStage() {
  const { c } = useTheme();
  return (
    <StageCard no={5} title={t('제자리 걸음 · 밀림')} verdict="wait" dim>
      <Text style={{ color: c.muted, fontSize: 12, lineHeight: 16 }}>{t('휠 로봇은 이 점검을 하지 않습니다.')}</Text>
    </StageCard>
  );
}

function DriftStage({ request }: { request: (r: ConfirmReq) => void }) {
  const { c } = useTheme();
  const ip = useRobot((s) => s.ip);
  const guard = useStandGuard();
  const homeGuard = useLegHomeGuard();
  const zmpGuard = useZmpCalibGuard();
  const [visualOpen, setVisualOpen] = useState(false);
  const [homeOpen, setHomeOpen] = useState(false);
  const [zmpOpen, setZmpOpen] = useState(false);
  const { cur, running, noReply, refused, failed, shown, done, begin } = useRobotRun('drift');
  const overFb = !!shown && Math.abs(shown.x_mm) >= DRIFT_FB_WARN_CM * 10;
  const overLr = !!shown && Math.abs(shown.y_mm) >= DRIFT_LR_WARN_CM * 10;
  const over = overFb || overLr;
  const drifted = [
    overFb && t('앞뒤 {v} cm 이상').replace('{v}', String(DRIFT_FB_WARN_CM)),
    overLr && t('좌우 {v} cm 이상').replace('{v}', String(DRIFT_LR_WARN_CM)),
  ].filter(Boolean).join(' · ');
  const verdict: Verdict = running ? 'measuring' : failed ? 'fail' : done ? (over ? 'warn' : 'ok') : 'wait';

  const start = () => begin(() => rest.commandStruct(ip, PROGRAM.QuadWalk, QUADWALK_CMD.GAIT_CHECK_TROT, { float: [DRIFT_SEC] }));
  const ask = () => request({
    title: t('제자리 걸음을 시작할까요?'),
    message: t('로봇이 제자리에서 약 {s}초 걷고 다시 섭니다. 주변 1 m 를 비우세요. 점검 중에는 조이스틱 입력이 무시됩니다.').replace('{s}', String(DRIFT_SEC)),
    confirmLabel: t('걷기 시작'), danger: true,
    run: () => { if (standAllowed()) start(); },
  });

  const cm = (mm: number) => `${mm >= 0 ? '+' : ''}${(mm / 10).toFixed(1)} cm`;
  const phaseText = !running ? null
    : !cur || cur.state === GAIT_CHECK.entering ? t('걷기 전환 중')
    : cur.state === GAIT_CHECK.walking ? t('걷는 중 {p}%').replace('{p}', String(cur.percent))
    : t('서는 중');
  const failText = refused ? refused
    : noReply ? (cur ? t('로봇이 응답하지 않습니다 — 연결을 확인하세요') : t('로봇이 응답하지 않습니다 — 로봇 소프트웨어가 이 점검을 지원하는지 확인하세요'))
    : cur?.reason === 1 ? t('서 있는 상태(모델 보행)에서만 시작할 수 있습니다')
    : cur?.reason === 2 ? t('로봇이 움직이고 있어 시작하지 않았습니다 — 멈춘 뒤 다시 측정하세요')
    : cur?.reason === 3 ? t('걷기로 전환하지 못했습니다')
    : cur?.reason === 5 ? t('걷기를 마친 뒤 제자리에 서지 못했습니다')
    : t('중지되었습니다 — 다시 측정하세요');
  return (
    <>
      <StageCard no={5} title={t('제자리 걸음 · 밀림')} verdict={verdict} active
        cond={running ? <Text style={{ color: c.accent2, fontSize: 12 }}>{phaseText}</Text>
          : <GuardLine guard={guard} ok={t('서 있음 — 측정할 수 있습니다')} />}>
        <Text style={{ color: c.muted, fontSize: 12, lineHeight: 16 }}>
          {t('로봇이 제자리에서 {s}초 걸은 뒤 다시 섭니다. 시작할 때와 다시 선 뒤의 몸통 위치 차이를 시작 방향 기준으로 잽니다.').replace('{s}', String(DRIFT_SEC))}
        </Text>
        <View style={styles.cells}>
          <Cell label={t('앞뒤 밀림 (+앞)')} value={shown ? cm(shown.x_mm) : '—'}
            basis={t('기준 ±{v} cm 미만').replace('{v}', String(DRIFT_FB_WARN_CM))} tone={shown ? (overFb ? 'warn' : 'ok') : undefined} />
          <Cell label={t('좌우 밀림 (+좌)')} value={shown ? cm(shown.y_mm) : '—'}
            basis={t('기준 ±{v} cm 미만').replace('{v}', String(DRIFT_LR_WARN_CM))} tone={shown ? (overLr ? 'warn' : 'ok') : undefined} />
          <Cell label={t('방향 변화')} value={shown ? `${shown.yaw_deg >= 0 ? '+' : ''}${shown.yaw_deg.toFixed(1)}°` : '—'} basis={t('참고')} />
        </View>
        {running && <ProgressLine percent={cur?.percent ?? 0} />}
        <View style={styles.foot}>
          {!running && guard.blocked && guard.fix && <CalibFixButton fix={guard.fix} />}
          {running
            ? <RunButton label={t('중지')} disabled={false} onPress={() => connection.sendMotion('stand')} />
            : <RunButton label={t('측정')} disabled={guard.blocked} onPress={ask} />}
          <RxButton label={t('육안검사')} enabled={!running} onPress={() => setVisualOpen(true)} />
          {!running && homeGuard.blocked && homeGuard.fix && <CalibFixButton fix={homeGuard.fix} />}
          <RxButton label={t('관절 홈포즈 세팅')} enabled={!running && !homeGuard.blocked} onPress={() => setHomeOpen(true)} />
          <RxButton label={t('무게 중심 보정')} enabled={!running && !zmpGuard.blocked}
            onPress={() => request(calibReq(t('무게 중심 오프셋 자동 보정'),
              t('보정이 끝날 때까지 로봇을 건드리지 마세요. 실행하면 로봇이 한 걸음 걸어 다리를 정렬한 뒤 자동 조정에 들어갑니다.'),
              null, zmpCalibAllowed, () => setZmpOpen(true)))} />
          <Text style={{ color: failed || (done && over) ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>
            {failed ? failText
              : done && over ? t('{d} 밀렸습니다 — 육안검사 → 관절 홈포즈 세팅 → 무게 중심 보정 순서로 진행하세요').replace('{d}', drifted)
              : t('앞뒤나 좌우로 밀리면 육안검사 → 관절 홈포즈 세팅 → 무게 중심 보정 순서로 진행하세요')}
          </Text>
        </View>
      </StageCard>
      {visualOpen && <VisualCheckModal onClose={() => setVisualOpen(false)} />}
      {homeOpen && <LegHomeSetFlow onClose={() => setHomeOpen(false)} />}
      {zmpOpen && <ZmpCalibModal onClose={() => setZmpOpen(false)} />}
    </>
  );
}

function CameraBasicStage({ no, stage }: { no: number; stage: (typeof CAMERA_STAGES)[number] }) {
  const { c, radius } = useTheme();
  const ip = useRobot((s) => s.ip);
  const result = useCameraCheck((s) => s.result);
  const error = useCameraCheck((s) => s.error);
  const [open, setOpen] = useState(false);
  useEffect(() => clearCameraCheck, []);
  const running = result?.state === 'running';
  const done = result?.state === 'done';
  const pct = running && result.duration_s > 0 ? Math.min(100, (result.elapsed_s / result.duration_s) * 100) : 0;
  const verdict: Verdict = running ? 'measuring' : done ? (worstVerdict(result.sensors) === 'pass' ? 'ok' : 'warn') : 'wait';
  const foot = error || (result?.state === 'failed' ? failText(result.error)
    : result?.state === 'aborted' ? t('측정을 중단했습니다')
    : t('카메라 6개의 FPS 를 10초 동안 잽니다'));
  return (
    <>
      <StageCard no={no} title={t(stage.title)} verdict={verdict} active>
        <View style={[styles.result, { backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.sm }]}>
          {result && (running || done)
            ? <CameraCheckTable check={result} />
            : <Text style={{ color: c.muted, fontSize: 12.5, lineHeight: 18 }}>{t(stage.measure)}{'\n'}{t(stage.judge)}</Text>}
        </View>
        {running && <ProgressLine percent={pct} />}
        <View style={styles.foot}>
          <RunButton label={running ? t('측정 중..') : t('측정')} disabled={running} onPress={() => { void startCameraCheck(ip); }} />
          <RxButton label={t(stage.rx)} enabled onPress={() => setOpen(true)} />
          <Text style={{ color: error || result?.state === 'failed' ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>{foot}</Text>
        </View>
      </StageCard>
      {open && <CameraBasicCheckModal onClose={() => setOpen(false)} />}
    </>
  );
}

function CameraDepthStage({ no, stage }: { no: number; stage: (typeof CAMERA_STAGES)[number] }) {
  const { c, radius } = useTheme();
  const ip = useRobot((s) => s.ip);
  const depth = useDepthCheck((s) => s.depth);
  const error = useDepthCheck((s) => s.error);
  const robot = useTelemetry((s) => s.robot);
  const sitting = !!robot && !robot.isStanding;
  const [open, setOpen] = useState(false);
  useEffect(() => loadWhileShown(() => loadDepthCheck(ip)), [ip]);
  const running = depth?.state === 'running' || depth?.state === 'awaiting';
  const shown = depth != null && depth.sensors.length > 0;
  const tones = shown ? depth.sensors.map((s) => depthVerdict(s).tone) : [];
  const needs = shown ? depth.sensors.filter((s) => s.needs_occ) : [];
  const blind = shown ? depth.sensors.filter((s) => s.result === 'ok' && (s.low_fill || !depthNow(s)?.frames)) : [];
  const occFailed = shown && !running ? depth.sensors.filter((s) => occCell(s).tone === 'fail') : [];
  const occKept = shown && !running ? depth.sensors.filter((s) => s.occ === 'kept' && s.before_verdict !== 'normal') : [];
  const names = (list: { id: number }[]) => list.map((s) => cameraName(s.id)).join('·');
  const verdict: Verdict = running && depth.action === 'measure' ? 'measuring'
    : shown && !running ? (tones.includes('ok') && tones.every((v) => v === 'ok' || v === 'off') ? 'ok' : 'warn') : 'wait';
  const foot = error
    || (blind.length ? t('{s} — depth 가 비어 있습니다. 렌즈가 가려졌거나 로봇이 앉아 있는지 확인하세요').replace('{s}', names(blind))
      : needs.length ? t('{s} — On-chip 캘리브레이션을 권장합니다').replace('{s}', names(needs))
      : occFailed.length ? t('{s} — On-chip 캘리브레이션에 실패했습니다(품질 판정과는 별개). 바닥이 잘 보이는지 확인하세요').replace('{s}', names(occFailed))
      : occKept.length ? t('{s} — 보정 결과가 나아지지 않아 기존 보정을 유지했습니다').replace('{s}', names(occKept))
      : t('하단 depth 카메라의 depth 품질을 잽니다 — 카메라마다 약 2초'));
  return (
    <>
      <StageCard no={no} title={t(stage.title)} verdict={verdict} active
        cond={robot && <GuardLine guard={{ blocked: sitting, reason: t('앉아 있음 — 세운 뒤 측정하세요') }} ok={t('서 있음 — 측정할 수 있습니다')} />}>
        <View style={[styles.result, { backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.sm }]}>
          {depth?.sim && <SimFakeNote />}
          {shown
            ? <DepthCheckTable depth={depth} />
            : <Text style={{ color: c.muted, fontSize: 12.5, lineHeight: 18 }}>{t(stage.measure)}{'\n'}{t(stage.judge)}</Text>}
        </View>
        <View style={styles.foot}>
          {!running && !robot?.isStanding && <CalibFixButton fix={standFix(robot)} disabled={!robot} />}
          <RunButton label={running ? t('측정 중..') : t('측정')} disabled={running || sitting}
            onPress={() => { void startDepthCheck(ip, 'measure'); }} />
          <RxButton label={t(stage.rx)} enabled={!running && !sitting} onPress={() => setOpen(true)} />
          <Text style={{ color: error || needs.length || blind.length || occFailed.length ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>{foot}</Text>
        </View>
      </StageCard>
      {open && <DepthOnChipModal onClose={() => setOpen(false)} />}
    </>
  );
}

function DepthCheckTable({ depth }: { depth: DepthCheck }) {
  const { c, fonts } = useTheme();
  const toneColor = (tone: CellTone) =>
    tone === 'ok' ? c.greenTx : tone === 'warn' ? c.amberTx : tone === 'fail' ? c.redTx : c.dim;
  const head: [string, string?][] = [[t('카메라')], ['FILL', t('화면 가운데 면적 40%(ROI)에서 depth 값이 있는 픽셀의 비율')], ['SUBPIXEL', t('바닥을 평면으로 맞춘 뒤 각 점이 평면에서 벗어난 정도를 시차(px)로 잰 RMS')],
    ['PLANE RMS', t('각 점이 바닥 평면에서 벗어난 정도를 mm 로 잰 RMS')], [t('거리'), t('카메라에서 맞춘 바닥 평면까지의 거리')],
    [t('품질'), t('측정한 depth 품질 판정')],
    [t('보정 결과'), t('마지막 On-chip 캘리브레이션 결과')]];
  return (
    <View style={{ gap: 4 }}>
      <View style={styles.trow}>
        {head.map(([h, help], i) => (
          <View key={h} style={{ flex: DEPTH_COL_FLEX[i], flexDirection: 'row', alignItems: 'center', gap: 4 }}>
            <Text style={{ color: c.muted, fontSize: 11, fontWeight: '700' }}>{h}</Text>
            {help && (
              <Tooltip events={['hover', 'click']} place="top" width={260}
                anchor={<View style={[styles.help, { borderColor: c.muted }]}><Text style={{ color: c.muted, fontSize: 9, fontWeight: '800' }}>?</Text></View>}>
                {help}
              </Tooltip>
            )}
          </View>
        ))}
      </View>
      {depth.sensors.map((s) => {
        const m = s.result !== 'running' && depthNow(s)?.frames ? depthNow(s) : null;
        const v = depthVerdict(s);
        const o = occCell(s);
        const vals = m ? [`${m.fill_rate.toFixed(1)}%`, `${m.subpixel_rms.toFixed(3)} px`, `${m.plane_rms_mm.toFixed(2)} mm`, `${Math.round(m.distance_mm)} mm`]
          : ['—', '—', '—', '—'];
        return (
          <View key={s.id} style={[styles.trow, { borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: c.line }]}>
            <Text style={{ flex: DEPTH_COL_FLEX[0], color: c.text, fontSize: 12, fontFamily: fonts.mono }} numberOfLines={1}>{cameraName(s.id)}</Text>
            {vals.map((x, i) => (
              <Text key={i} style={{ flex: DEPTH_COL_FLEX[1 + i], color: m ? c.text : c.dim, fontSize: 12, fontFamily: fonts.mono }} numberOfLines={1}>{x}</Text>
            ))}
            <Text style={{ flex: DEPTH_COL_FLEX[5], color: toneColor(v.tone), fontSize: 12, fontWeight: '700' }} numberOfLines={1}>{v.text}</Text>
            <Text style={{ flex: DEPTH_COL_FLEX[6], color: o.tone === 'off' ? c.muted : toneColor(o.tone), fontSize: 12, fontWeight: '700' }} numberOfLines={1}>{o.text}</Text>
          </View>
        );
      })}
    </View>
  );
}
const DEPTH_COL_FLEX = [1.1, 0.9, 1.1, 1.1, 0.9, 1, 1.3];

function CameraUserExtrinsicStage({ no, stage }: { no: number; stage: (typeof CAMERA_STAGES)[number] }) {
  const { c, radius } = useTheme();
  const ip = useRobot((s) => s.ip);
  const ux = useUserExtrinsic((s) => s.ux);
  const error = useUserExtrinsic((s) => s.error);
  const robot = useTelemetry((s) => s.robot);
  const sitting = !!robot && !robot.isStanding;
  const [open, setOpen] = useState(false);
  useEffect(() => loadWhileShown(() => loadUserExtrinsic(ip)), [ip]);
  const running = ux?.state === 'running';
  const shown = ux != null && ux.sensors.length > 0;
  const done = shown && !running;
  const needs = done ? ux.sensors.filter((s) => s.needs_align) : [];
  const failed = done ? ux.sensors.filter((s) => s.result !== 'ok') : [];
  const names = (list: { id: number }[]) => list.map((s) => cameraName(s.id)).join('·');
  const verdict: Verdict = running ? 'measuring' : done ? (needs.length || failed.length ? 'warn' : 'ok') : 'wait';
  const foot = error
    || (failed.length ? t('{s} — 바닥 평면을 찾지 못했습니다. 카메라가 켜져 있고 바닥이 보이는지 확인하세요').replace('{s}', names(failed))
      : needs.length ? t('{s} — 위치 보정을 권장합니다').replace('{s}', names(needs))
      : done && ux.on_board ? t('보드 위에서 쟀습니다 — 이웃 카메라와의 x · y · yaw 까지 봤습니다')
      : t('바닥으로는 x · y · yaw 를 볼 수 없습니다 — 보드 위에서 재면 함께 봅니다 · 약 4초'));
  return (
    <>
      <StageCard no={no} title={t(stage.title)} verdict={verdict} active
        cond={robot && <GuardLine guard={{ blocked: sitting, reason: t('앉아 있음 — 세운 뒤 측정하세요') }} ok={t('서 있음 — 측정할 수 있습니다')} />}>
        <View style={[styles.result, { backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.sm }]}>
          {shown
            ? <UxTables ux={ux} verdict />
            : <Text style={{ color: c.muted, fontSize: 12.5, lineHeight: 18 }}>{t(stage.measure)}{'\n'}{t(stage.judge)}</Text>}
        </View>
        <View style={styles.foot}>
          {!running && !robot?.isStanding && <CalibFixButton fix={standFix(robot)} disabled={!robot} />}
          <RunButton label={running ? t('측정 중..') : t('측정')} disabled={running || sitting}
            onPress={() => { void startUserExtrinsic(ip); }} />
          <RxButton label={t(stage.rx)} enabled={!running} onPress={() => setOpen(true)} />
          <Text style={{ color: error || needs.length || failed.length ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>{foot}</Text>
        </View>
      </StageCard>
      {open && <DepthExtrinsicModal onClose={() => setOpen(false)} />}
    </>
  );
}

function CameraCheckTable({ check }: { check: CameraCheck }) {
  const { c, fonts } = useTheme();
  const done = check.state === 'done';
  const toneColor = (tone: CellTone) =>
    tone === 'ok' ? c.greenTx : tone === 'warn' ? c.amberTx : tone === 'fail' ? c.redTx : c.dim;
  const head = [t('카메라'), 'STATUS', 'USB SPEED', 'RGB', 'IR', 'Depth', 'PROJ', t('판정')];
  const notes = done
    ? check.sensors.flatMap((s) => [
      s.verdict === 'fail' ? { id: s.id, text: reasonText(s), tone: c.redTx } : null,
      s.reason === 'sleeping' ? { id: s.id, text: reasonText(s), tone: c.dim } : null,
      usbNote(s) ? { id: s.id, text: usbNote(s), tone: c.amberTx } : null,
    ]).filter((n): n is { id: number; text: string; tone: string } => n != null)
    : [];
  const cell = (text: string, color: string, flex: number, bold = false) => (
    <Text style={{ flex, color, fontSize: 12, fontFamily: fonts.mono, fontWeight: bold ? '700' : '400' }} numberOfLines={1}>{text}</Text>
  );
  return (
    <View style={{ gap: 4 }}>
      <View style={styles.trow}>
        {head.map((h, i) => <Text key={h} style={{ flex: COL_FLEX[i], color: c.muted, fontSize: 11, fontWeight: '700' }}>{h}</Text>)}
      </View>
      {check.sensors.map((s) => {
        const st = statusCell(s.status);
        const failed = done && s.verdict === 'fail' ? s.reason_streams : [];
        return (
          <View key={s.id} style={[styles.trow, { borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: c.line }]}>
            {cell(cameraName(s.id), c.text, COL_FLEX[0])}
            {cell(st.text, toneColor(st.tone), COL_FLEX[1])}
            {cell(usbLabel(s.usb) || '—', s.usb === 2 ? c.amberTx : s.usb === 3 ? c.text : c.dim, COL_FLEX[2])}
            {STREAM_KEYS.map((k, i) => {
              const v = s.streams[k];
              if (!done || !v) {
                const f = fpsCell(v?.current);
                return <Text key={k} style={{ flex: COL_FLEX[3 + i], color: toneColor(f.tone), fontSize: 12, fontFamily: fonts.mono }}>{f.text}</Text>;
              }
              const bad = failed.includes(k) || (s.verdict === 'fail' && s.reason_streams.length === 0);
              return (
                <Text key={k} style={{ flex: COL_FLEX[3 + i], color: s.verdict === 'skip' ? c.dim : bad ? c.redTx : c.greenTx, fontSize: 12, fontFamily: fonts.mono }}>
                  {`${v.median}/${v.target}`}{v.drops > 0 ? ` ↓${v.drops}` : ''}
                </Text>
              );
            })}
            {cell(projCell(s.status), s.status.projector_on ? c.amberTx : c.dim, COL_FLEX[6])}
            <View style={{ flex: COL_FLEX[7], alignItems: 'flex-start' }}>
              {done && s.verdict ? <VerdictChip v={s.verdict} reason={s.reason} /> : <Text style={{ color: c.dim, fontSize: 12 }}>—</Text>}
            </View>
          </View>
        );
      })}
      {notes.map((n, i) => (
        <Text key={i} style={{ color: n.tone, fontSize: 12, lineHeight: 17 }}>{`${cameraName(n.id)} — ${n.text}`}</Text>
      ))}
    </View>
  );
}
const COL_FLEX = [1.2, 1, 1.1, 1, 1, 1, 0.7, 1.1];

function VerdictChip({ v, reason }: { v: CameraCheckVerdict; reason?: CameraCheckReason | null }) {
  const { c } = useTheme();
  const tone = v === 'pass' ? { bg: 'rgba(63,185,80,0.14)', line: 'rgba(63,185,80,0.55)', tx: c.greenTx }
    : v === 'fail' ? { bg: 'rgba(231,51,28,0.10)', line: 'rgba(255,107,94,0.55)', tx: c.redTx }
    : { bg: c.elev, line: c.line, tx: c.dim };
  return (
    <View style={[styles.pill, { backgroundColor: tone.bg, borderColor: tone.line }]}>
      <Text style={{ color: tone.tx, fontSize: 11, fontWeight: '700' }}>{verdictLabel(v, reason)}</Text>
    </View>
  );
}

const verdictOf = (s: SampleState, ok: boolean): Verdict =>
  s.phase === 'measuring' ? 'measuring' : s.phase === 'done' ? (ok ? 'ok' : 'warn') : 'wait';

function GuardLine({ guard, ok }: { guard: CalibGuard; ok: string }) {
  const { c } = useTheme();
  return guard.blocked
    ? <Text style={{ color: c.redbright, fontSize: 12 }}>⛔ {guard.reason}</Text>
    : <Text style={{ color: c.muted, fontSize: 12 }}>✓ {ok}</Text>;
}

function FootNote({ state, text }: { state: SampleState; text: string }) {
  const { c } = useTheme();
  const failed = state.phase === 'failed';
  return (
    <Text style={{ color: failed ? c.amberTx : c.muted, fontSize: 11.5, flex: 1, minWidth: 160 }}>
      {failed ? t('로봇 상태 수신이 부족해 판정하지 못했습니다 — 연결을 확인하고 다시 측정하세요') : text}
    </Text>
  );
}

function ProgressLine({ percent }: { percent: number }) {
  const { c, radius } = useTheme();
  const p = Math.max(0, Math.min(100, Math.round(percent)));
  return (
    <View style={{ flexDirection: 'row', alignItems: 'center', gap: 8 }}>
      <View style={{ flex: 1, height: 6, borderRadius: radius.sm, backgroundColor: c.elev, overflow: 'hidden' }}>
        <View style={{ width: `${p}%`, height: '100%', backgroundColor: c.accent }} />
      </View>
      <Text style={{ color: c.accent2, fontSize: 12, fontWeight: '700', minWidth: 40, textAlign: 'right' }}>{p}%</Text>
    </View>
  );
}

function StageCard({ no, title, cond, verdict, active, dim, children }: {
  no: number; title: string; cond?: React.ReactNode; verdict: Verdict; active?: boolean; dim?: boolean; children?: React.ReactNode;
}) {
  const { c, radius } = useTheme();
  const tone = verdict === 'ok' ? { bg: 'rgba(63,185,80,0.14)', line: 'rgba(63,185,80,0.55)', tx: c.greenTx, label: t('정상') }
    : verdict === 'warn' ? { bg: 'rgba(210,153,34,0.12)', line: 'rgba(210,153,34,0.5)', tx: c.amberTx, label: t('주의') }
    : verdict === 'bad' ? { bg: 'rgba(231,51,28,0.10)', line: 'rgba(255,107,94,0.55)', tx: c.redTx, label: t('불량') }
    : verdict === 'measuring' ? { bg: 'rgba(77,156,245,0.12)', line: 'rgba(77,156,245,0.5)', tx: c.accent2, label: t('측정 중') }
    : verdict === 'info' ? { bg: 'rgba(77,156,245,0.12)', line: 'rgba(77,156,245,0.5)', tx: c.accent2, label: t('측정 완료') }
    : verdict === 'fail' ? { bg: 'rgba(231,51,28,0.10)', line: 'rgba(255,107,94,0.55)', tx: c.redTx, label: t('중단') }
    : { bg: c.elev, line: c.line, tx: c.dim, label: t('대기') };
  const noSkin = verdict === 'ok' ? tone
    : active ? { bg: 'rgba(77,156,245,0.18)', line: 'rgba(77,156,245,0.6)', tx: c.accent2 }
    : { bg: c.elev, line: c.line, tx: c.muted };
  return (
    <View style={[styles.card, { backgroundColor: c.panel, borderColor: active ? 'rgba(77,156,245,0.6)' : c.line, borderRadius: radius.md, opacity: dim ? 0.6 : 1 }]}>
      <View style={[styles.no, { backgroundColor: noSkin.bg, borderColor: noSkin.line }]}>
        <Text style={{ color: noSkin.tx, fontSize: 14, fontWeight: '800' }}>{no}</Text>
      </View>
      <View style={{ flex: 1, minWidth: 0, gap: 6 }}>
        <View style={styles.head}>
          <Text style={{ color: c.text, fontSize: 15, fontWeight: '700' }}>{title}</Text>
          {cond}
          <View style={{ flex: 1 }} />
          <View style={[styles.pill, { backgroundColor: tone.bg, borderColor: tone.line }]}>
            <Text style={{ color: tone.tx, fontSize: 11, fontWeight: '700' }}>{tone.label}</Text>
          </View>
        </View>
        {children}
      </View>
    </View>
  );
}

function Cell({ label, value, basis, tone }: { label: string; value: string; basis: string; tone?: 'ok' | 'warn' | 'bad' }) {
  const { c, fonts, radius } = useTheme();
  const skin = tone === 'ok' ? { bg: 'rgba(63,185,80,0.10)', line: 'rgba(63,185,80,0.5)' }
    : tone === 'warn' ? { bg: 'rgba(210,153,34,0.10)', line: 'rgba(210,153,34,0.5)' }
    : tone === 'bad' ? { bg: 'rgba(231,51,28,0.10)', line: 'rgba(255,107,94,0.55)' } : { bg: c.elev, line: c.line };
  return (
    <View style={[styles.cell, { backgroundColor: skin.bg, borderColor: skin.line, borderRadius: radius.sm }]}>
      <Text style={{ color: c.muted, fontSize: 11 }} numberOfLines={1}>{label}</Text>
      <Text style={{ color: c.text, fontSize: 13, fontFamily: fonts.mono, marginTop: 1 }}>{value}</Text>
      <Text style={{ color: c.dim, fontSize: 10.5, marginTop: 1 }}>{basis}</Text>
    </View>
  );
}

const measureLabel = (s: SampleState) => s.phase === 'measuring' ? `${Math.round(s.progress * 100)}%` : t('측정');

function RunButton({ label, disabled, onPress }: { label: string; disabled: boolean; onPress: () => void }) {
  const { c, radius } = useTheme();
  return (
    <Tappable disabled={disabled} onPress={disabled ? undefined : onPress}
      style={[styles.run, { backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.sm, opacity: disabled ? 0.4 : 1 }]}>
      <Text style={{ color: c.text, fontSize: 15, fontWeight: '800' }}>{label}</Text>
    </Tappable>
  );
}

function RxButton({ label, enabled, onPress }: { label: string; enabled: boolean; onPress: () => void }) {
  const { c, radius } = useTheme();
  return (
    <Tappable disabled={!enabled} onPress={enabled ? onPress : undefined}
      style={[styles.rx, { borderRadius: radius.sm, backgroundColor: 'rgba(77,156,245,0.12)', borderColor: 'rgba(77,156,245,0.6)', opacity: enabled ? 1 : 0.4 }]}>
      <Icon name="wrench" size={15} color={c.accent2} />
      <Text style={{ color: c.accent2, fontSize: 13, fontWeight: '800' }}>{label}</Text>
    </Tappable>
  );
}

const styles = StyleSheet.create({
  stages: { gap: 10, marginLeft: 14 },
  result: { borderWidth: 1, paddingHorizontal: 12, paddingVertical: 10, minHeight: 44, justifyContent: 'center' },
  card: { borderWidth: 1, paddingHorizontal: 14, paddingVertical: 12, flexDirection: 'row', gap: 12, alignItems: 'flex-start' },
  no: { width: 34, height: 34, borderRadius: 17, borderWidth: 1.5, alignItems: 'center', justifyContent: 'center' },
  head: { flexDirection: 'row', alignItems: 'center', gap: 8, flexWrap: 'wrap', minHeight: 34 },
  pill: { height: 20, paddingHorizontal: 8, borderRadius: 6, borderWidth: 1, alignItems: 'center', justifyContent: 'center' },
  cells: { flexDirection: 'row', flexWrap: 'wrap', gap: 6 },
  cell: { flexGrow: 1, flexBasis: 150, borderWidth: 1, paddingHorizontal: 9, paddingVertical: 6 },
  foot: { flexDirection: 'row', alignItems: 'center', gap: 8, flexWrap: 'wrap', marginTop: 2 },
  run: { height: 42, minWidth: 96, paddingHorizontal: 14, borderWidth: 1, alignItems: 'center', justifyContent: 'center' },
  rx: { height: 42, paddingHorizontal: 12, borderWidth: 1, flexDirection: 'row', alignItems: 'center', gap: 6 },
  trow: { flexDirection: 'row', alignItems: 'center', gap: 6, paddingVertical: 3 },
  help: { width: 13, height: 13, borderRadius: 7, borderWidth: 1, alignItems: 'center', justifyContent: 'center' },
});

import { useEffect, useState } from 'react';
import { View, Text } from 'react-native';
import { useTheme } from '@/theme';
import { useRobot } from '@/store/robot';
import { Segmented } from '@/components/ui/controls';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { notify } from '@/components/DoneToast';
import { INI_SOURCES, type IniFile } from '@/lib/iniSetting';
import { guessLivoxModel, type LivoxModel, type StackBox } from '@/lib/mountTf';
import { planOf, patchCalib, val, SLOTS } from '@/lib/robotTf';
import { H2, Desc, SBtn } from './common';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

const HAL = INI_SOURCES.find((s) => s.key === 'hal')!;

export const livoxModelsOf = (f: IniFile): Record<number, LivoxModel> =>
  Object.fromEntries(SLOTS.map((i) => [i, guessLivoxModel(val(f, 'CALIB', `TF_SENSOR${i}`))]));
export const readLivoxModels = (ip: string) => HAL.get(ip).then(livoxModelsOf);

export function RobotTfSection({ boxes, models, onModels }: {
  boxes: StackBox[];
  models: Record<number, LivoxModel>;
  onModels: (m: Record<number, LivoxModel>) => void;
}) {
  const { c, fonts, radius } = useTheme();
  const ip = useRobot((s) => s.ip);
  const conn = useRobot((s) => s.conn);
  const gait = useRobot((s) => s.gait);
  const [file, setFile] = useState<IniFile | null>(null);
  const [err, setErr] = useState('');
  const [busy, setBusy] = useState(false);
  const [confirm, setConfirm] = useState(false);
  const [needRestart, setNeedRestart] = useState(false);

  const load = () => HAL.get(ip).then((f) => {
    setFile(f); setErr('');
    onModels(livoxModelsOf(f));
  }).catch((e) => { setFile(null); setErr(restErrorText(e)); });
  useEffect(() => { if (conn === 'connected') load(); }, [conn, ip]); // eslint-disable-line react-hooks/exhaustive-deps

  const plans = planOf(file, boxes, models);
  const changes = plans.flatMap((p) => p.changes);
  const resting = gait === 'SITTING' || gait === 'CONTROL_OFF';

  const save = async () => {
    setConfirm(false); setBusy(true);
    try {
      const fresh = await HAL.get(ip);
      setFile(await HAL.put(ip, patchCalib(fresh.sections, planOf(fresh, boxes, models).flatMap((p) => p.changes))));
      setNeedRestart(true);
      notify(t('로봇 TF 를 저장했습니다 — HAL 을 다시 시작하면 반영됩니다'));
    } catch (e: any) {
      notify(`${t('저장 실패')}: ${restErrorText(e)}`, 'warn');
    } finally { setBusy(false); }
  };
  const restart = async () => {
    setBusy(true);
    try { await HAL.apply.run(ip); setNeedRestart(false); notify(t('HAL 을 다시 시작했습니다')); }
    catch (e: any) { notify(`${t('다시 시작하지 못했습니다')}: ${restErrorText(e)}`, 'warn'); }
    finally { setBusy(false); }
  };

  const mono = { fontFamily: fonts.mono, fontSize: 10 } as const;
  return (
    <View style={{ marginTop: 22 }}>
      <H2>📐 {t('로봇 TF (LiDAR 장착 위치)')}</H2>
      <Desc>{t('페이로드 구성(뒤판 모듈·로봇 버전)으로 LiDAR 장착 위치를 계산해 HAL 설정에 넣습니다. 뒤 LiDAR 는 뒤판에 쌓은 모듈 높이만큼 올라갑니다.')}</Desc>
      {err ? <Text style={{ color: c.redbright, fontSize: 11, marginBottom: 8 }}>{t('HAL 설정을 읽지 못했습니다')} — {err}</Text> : null}
      {file && !plans.length ? (
        <Text style={{ color: c.dim, fontSize: 11, marginBottom: 8 }}>{t('HAL 설정에 LiDAR 칸(SENSOR_11·12)이 없습니다')}</Text>
      ) : null}
      {plans.map((p) => (
        <View key={p.idx} style={{ borderWidth: 1, borderColor: p.changes.length ? c.accent : c.line, borderRadius: radius.sm, padding: 10, marginBottom: 8 }}>
          <View style={{ flexDirection: 'row', alignItems: 'center', gap: 8, marginBottom: 6 }}>
            <Text style={{ flex: 1, color: c.text, fontSize: 12, fontWeight: '700' }}>
              SENSOR_{p.idx} · {p.ouster ? 'Ouster OS1' : `Livox ${p.front ? t('전방') : t('후방')}`}
              {!p.enabled ? <Text style={{ color: c.dim, fontWeight: '400' }}>  ({t('꺼짐')})</Text> : null}
            </Text>
            <Text style={{ color: p.changes.length ? c.accent : c.muted, fontSize: 10 }}>
              {p.changes.length ? t('바뀜') : t('같음')}
            </Text>
          </View>
          {!p.ouster ? (
            <View style={{ marginBottom: 6 }}>
              <Segmented options={[{ key: 'mid360', label: 'MID-360' }, { key: 'mid360s', label: 'MID-360S' }]}
                value={models[p.idx] ?? 'mid360'} onChange={(m) => onModels({ ...models, [p.idx]: m as LivoxModel })} />
            </View>
          ) : null}
          <Text style={[mono, { color: c.muted }]}>{t('지금')}  {p.cur ?? t('(없음)')}</Text>
          <Text style={[mono, { color: p.changes.length ? c.text : c.muted }]}>{t('계산')}  {p.next}</Text>
          {p.changes.filter((x) => x.key.startsWith('TF_SENSOR_IMU_')).map((x) => (
            <Text key={x.key} style={[mono, { color: c.muted, marginTop: 2 }]}>IMU  {x.from} → {x.to}</Text>
          ))}
        </View>
      ))}
      <View style={{ flexDirection: 'row', justifyContent: 'flex-end', gap: 8, flexWrap: 'wrap' }}>
        <SBtn kind="ghost" icon="download" label={t('다시 읽기')} onPress={load} disabled={busy} />
        {needRestart ? <SBtn kind="ghost" icon="recover" label={t('HAL 재시작')} onPress={restart} disabled={busy || !resting} /> : null}
        <SBtn kind="primary" icon="save" label={t('HAL 에 저장')} onPress={() => setConfirm(true)} disabled={busy || !changes.length} />
      </View>
      {needRestart && !resting ? (
        <Text style={{ color: c.muted, fontSize: 10, textAlign: 'right', marginTop: 4 }}>{t('HAL 재시작은 로봇을 앉히거나 제어를 끈 뒤에 할 수 있습니다')}</Text>
      ) : null}
      {confirm && (
        <ConfirmModal title={t('로봇 TF 저장')}
          message={`${changes.map((x) => `${x.key}\n  ${x.from ?? t('(없음)')}\n→ ${x.to}`).join('\n')}\n\n${t('HAL config.ini [CALIB] 에 저장합니다. HAL 을 다시 시작해야 반영되며, 그동안 카메라·LiDAR 가 몇 초 끊깁니다.')}`}
          confirmLabel={t('저장')} onConfirm={save} onClose={() => setConfirm(false)} />
      )}
    </View>
  );
}

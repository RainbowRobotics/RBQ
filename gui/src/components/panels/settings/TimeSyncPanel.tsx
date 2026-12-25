import { useEffect, useState } from 'react';
import { View, Text } from 'react-native';
import { useTheme } from '@/theme';
import { useRobot } from '@/store/robot';
import { actions } from '@/lib/rest';
import { Toggle } from '@/components/ui/controls';
import { normalizeTimeSync, type TimeSync } from '@/lib/timeSync';
import { H2, Desc, TRow, S } from './common';
import { t } from '@/lib/i18n';

export function TimeSyncPanel() {
  const { c } = useTheme();
  const ip = useRobot((s) => s.ip);
  const [st, setSt] = useState<TimeSync | null | undefined>(undefined);
  const [busy, setBusy] = useState(false);
  const [msg, setMsg] = useState('');
  const [msgOk, setMsgOk] = useState(false);

  useEffect(() => {
    let alive = true;
    setSt(undefined);
    actions.timeSync(ip).then((r) => { if (alive) setSt(normalizeTimeSync(r)); }).catch(() => { if (alive) setSt(null); });
    return () => { alive = false; };
  }, [ip]);

  const change = async (v: boolean) => {
    setBusy(true);
    try {
      const now = normalizeTimeSync(await actions.timeSyncSet(ip, v));
      if (now?.enabled !== v) throw new Error('time sync not changed');
      setSt(now);
      setMsg(t(v ? '켰습니다 — 인터넷에 연결되면 시계를 맞춥니다' : '껐습니다 — 로봇 시계를 그대로 둡니다'));
      setMsgOk(true);
    } catch {
      setMsg(t('바꾸지 못했습니다 — 제어권과 로봇 연결을 확인하세요'));
      setMsgOk(false);
      setSt(normalizeTimeSync(await actions.timeSync(ip).catch(() => null)));
    }
    setBusy(false);
  };

  const sub = st === undefined ? t('읽는 중…')
    : st === null ? t('읽기 실패 — 로봇 연결과 로봇 소프트웨어 버전을 확인하세요')
      : !st.supported ? t('이 로봇에서는 바꿀 수 없습니다')
        : !st.enabled ? t('꺼짐') : t(st.synchronized ? '인터넷 시각에 맞춰져 있습니다' : '아직 맞추지 못했습니다 — 인터넷 연결을 기다립니다');
  return (
    <View>
      <H2>{t('시각 동기화')}</H2>
      <Desc>{t('로봇이 인터넷에 연결되면 로봇 PC 의 시계를 인터넷 시각에 맞춥니다. 로그와 녹화의 시각이 실제 시각과 맞습니다.')}</Desc>
      <TRow nm={t('인터넷 시각 동기화')} sub={sub}
        right={<Toggle value={!!st?.enabled} disabled={busy || !st?.supported} onChange={change} />} />
      {msg ? <Text style={{ color: msgOk ? c.greenTx : c.amber, fontSize: 11, marginTop: 10 }}>{msg}</Text> : null}
      <View style={[S.note, { borderColor: c.line, marginTop: 14, marginBottom: 0 }]}>
        <Text style={{ color: c.muted, fontSize: 12 }}>{t('로봇 시계가 실제 시각과 많이 다르면 처음 맞출 때 시각이 한 번에 바뀝니다. 끄면 시계가 조금씩 어긋날 수 있습니다. 바꾼 값은 바로 적용되고 로봇에 저장됩니다.')}</Text>
      </View>
    </View>
  );
}

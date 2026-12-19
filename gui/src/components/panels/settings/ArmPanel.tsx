import { useEffect, useState } from 'react';
import { View, Text } from 'react-native';
import { useTheme } from '@/theme';
import { useRobot } from '@/store/robot';
import { actions } from '@/lib/rest';
import { Toggle } from '@/components/ui/controls';
import { normalizeArmBootCheck, type ArmBootCheck } from '@/lib/armBootCheck';
import { H2, Desc, TRow, S } from './common';
import { t } from '@/lib/i18n';

export function ArmPanel() {
  const { c } = useTheme();
  const ip = useRobot((s) => s.ip);
  const [st, setSt] = useState<ArmBootCheck | null | undefined>(undefined);
  const [busy, setBusy] = useState(false);
  const [msg, setMsg] = useState('');
  const [msgOk, setMsgOk] = useState(false);

  const read = async () => setSt(normalizeArmBootCheck(await actions.armBootCheck(ip)));
  useEffect(() => { read().catch(() => setSt(null)); }, [ip]); // eslint-disable-line react-hooks/exhaustive-deps

  const change = async (v: boolean) => {
    setBusy(true);
    try {
      await actions.armBootCheckSet(ip, v);
      await read();
      setMsg(t(v ? '켰습니다 — 다음 부팅부터 팔을 찾습니다' : '껐습니다 — 다음 부팅부터 팔을 찾지 않습니다'));
      setMsgOk(true);
    } catch {
      setMsg(t('바꾸지 못했습니다 — 제어권과 로봇 연결을 확인하세요'));
      setMsgOk(false);
    }
    setBusy(false);
  };

  if (st && !st.canFd) {
    return (
      <>
        <H2>{t('로봇 팔')}</H2>
        <Desc>{t('이 로봇에서는 쓸 수 없습니다 (CAN FD 기체 전용)')}</Desc>
      </>
    );
  }
  return (
    <View>
      <H2>{t('로봇 팔')}</H2>
      <Desc>{t('부팅할 때 팔 전원(48 V)을 켜고 팔이 응답하는지 최대 20초 기다립니다. 응답이 없으면 전원을 다시 끕니다. 팔을 달지 않는 로봇은 꺼 두면 부팅이 그만큼 빨라집니다.')}</Desc>
      <TRow nm={t('부팅 때 팔 찾기')}
        sub={st === undefined ? t('읽는 중…') : st === null ? t('읽기 실패 — 로봇 연결 확인')
          : `${t('이 로봇의 기본값')}: ${t(st.def ? '켜짐' : '꺼짐')}`}
        right={<Toggle value={!!st?.enabled} disabled={busy || !st} onChange={change} />} />
      {msg ? <Text style={{ color: msgOk ? c.greenTx : c.amber, fontSize: 11, marginTop: 10 }}>{msg}</Text> : null}
      <View style={[S.note, { borderColor: c.line, marginTop: 14, marginBottom: 0 }]}>
        <Text style={{ color: c.muted, fontSize: 12 }}>{t('바꾼 값은 로봇에 저장되고 다음 부팅부터 적용됩니다. 팔은 로봇을 끈 상태에서 달고 떼세요.')}</Text>
      </View>
    </View>
  );
}

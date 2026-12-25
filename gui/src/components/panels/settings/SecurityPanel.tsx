import { useState } from 'react';
import { View, Text } from 'react-native';
import { useTheme } from '@/theme';
import { useRobot } from '@/store/robot';
import { useFeatures } from '@/store/capability';
import { useRobots, passwordKeyFor } from '@/store/robots';
import { connection } from '@/lib/connection';
import { rest } from '@/lib/rest';
import { PASSWORD_CHANGE_OPEN, errorCodeOf, passwordErrorText, validateNewPassword } from '@/lib/robotSecurity';
import { H2, Desc, TRow, EditField, SBtn, S } from './common';
import { t } from '@/lib/i18n';

export function SecurityPanel() {
  const { c } = useTheme();
  const ip = useRobot((s) => s.ip);
  const auth = useFeatures((s) => s.auth);
  const [cur, setCur] = useState('');
  const [next, setNext] = useState('');
  const [again, setAgain] = useState('');
  const [msg, setMsg] = useState('');
  const [msgOk, setMsgOk] = useState(false);
  const [busy, setBusy] = useState(false);

  const change = async () => {
    const bad = validateNewPassword(next, again);
    if (bad) { setMsg(passwordErrorText(bad)); setMsgOk(false); return; }
    setBusy(true);
    try {
      await rest.changePassword(ip, cur, next);
      const key = passwordKeyFor();
      if (key) useRobots.getState().setPassword(key, next);
      setCur(''); setNext(''); setAgain('');
      setMsg(t('로봇 비밀번호를 바꿨습니다 — 이 기기는 새 비밀번호를 기억합니다. 다른 기기는 다음 연결 때 새 비밀번호를 묻습니다')); setMsgOk(true);
      connection.fetchFeatures();
    } catch (e) {
      setMsg(passwordErrorText(errorCodeOf(e))); setMsgOk(false);
    } finally {
      setBusy(false);
    }
  };

  return (
    <View>
      <H2>{t('로봇 비밀번호')}</H2>
      <Desc>{t('앱이 이 로봇에 연결할 때 묻는 비밀번호입니다(계정 rb). 로봇 웹 화면·REST API 도 같은 비밀번호를 씁니다. 로봇마다 다르게 둘 수 있습니다.')}</Desc>
      {PASSWORD_CHANGE_OPEN ? (
        <View style={[S.note, { borderColor: c.line }]}>
          <Text style={{ color: c.text, fontSize: 12 }}>{t('여기서 바꾸는 것: 로봇 비밀번호 — 앱 연결 · 로봇 웹 화면 · REST API')}</Text>
          <Text style={{ color: c.muted, fontSize: 12, marginTop: 4 }}>{t('여기서 안 바뀌는 것: 와이파이 비밀번호(로봇 공유기) · 로봇 PC 로그인(SSH) · 연구 계정')}</Text>
        </View>
      ) : null}
      {auth ? (
        <>
          <TRow nm={t('지금 쓰는 로봇 비밀번호')} sub={t('모든 로봇 공통인지, 이 로봇에만 정한 비밀번호(스티커 등)인지')} right={
            <Text style={{ color: auth.common_password ? c.amber : c.greenTx, fontSize: 13, fontWeight: '600' }}>
              {auth.common_password ? t('모든 로봇 공통') : t('이 로봇만의 비밀번호')}
            </Text>} />
          <TRow nm={t('보안 모드')} sub={t('켜져 있으면 로봇 밖에서 SDK·옛 포트로 들어오는 길이 닫힙니다(출고 때 정함)')} right={
            <Text style={{ color: c.text, fontSize: 13, fontWeight: '600' }}>{auth.secure_mode ? t('켜짐') : t('꺼짐')}</Text>} />
          {PASSWORD_CHANGE_OPEN ? (
            <>
              <View style={{ marginTop: 14 }}>
                <EditField label={t('지금 로봇 비밀번호')} value={cur} onChangeText={setCur} secure />
                <EditField label={t('새 로봇 비밀번호 (8자 이상)')} value={next} onChangeText={setNext} secure />
                <EditField label={t('새 로봇 비밀번호 확인')} value={again} onChangeText={setAgain} onSubmit={change} secure />
              </View>
              <View style={S.actions}>
                <SBtn kind="primary" icon="save" label={t('로봇 비밀번호 바꾸기')} disabled={busy || !cur || !next || !again} onPress={change} />
              </View>
              {msg ? <Text style={{ color: msgOk ? c.greenTx : c.amber, fontSize: 11, marginTop: 10 }}>{msg}</Text> : null}
              <View style={[S.note, { borderColor: c.line, marginTop: 14, marginBottom: 0 }]}>
                <Text style={{ color: c.muted, fontSize: 12 }}>{t('로봇 비밀번호를 잊었으면 지원팀에 연락하세요 — 로봇에서 출고 스티커 비밀번호로 되돌릴 수 있습니다.')}</Text>
              </View>
            </>
          ) : null}
        </>
      ) : PASSWORD_CHANGE_OPEN ? (
        <Desc>{t('이 로봇 소프트웨어는 비밀번호 바꾸기를 지원하지 않습니다 — 업데이트하세요')}</Desc>
      ) : null}
    </View>
  );
}

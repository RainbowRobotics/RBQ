import { useState } from 'react';
import { Text, View } from 'react-native';
import { useTheme } from '@/theme';
import { useRobot } from '@/store/robot';
import { rest, HttpError, type InternetCheckResp } from '@/lib/rest';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';
import { H2, Desc, SBtn } from '@/components/panels/settings/common';

export function InternetCheckPanel() {
  const { c } = useTheme();
  const connected = useRobot((s) => s.conn === 'connected');
  const [busy, setBusy] = useState(false);
  const [res, setRes] = useState<{ r: InternetCheckResp; at: Date } | null>(null);
  const [err, setErr] = useState('');

  const check = () => {
    setBusy(true); setErr('');
    rest.internetCheck('')
      .then((r) => setRes({ r, at: new Date() }))
      .catch((e: unknown) => {
        setRes(null);
        setErr(e instanceof HttpError && e.status === 404
          ? t('이 로봇 소프트웨어는 인터넷 확인을 지원하지 않습니다 — 로봇을 업데이트하세요')
          : restErrorText(e));
      })
      .finally(() => setBusy(false));
  };

  const line = (ok: boolean, label: string, detail: string) => (
    <View style={{ flexDirection: 'row', gap: 8, alignItems: 'baseline' }}>
      <Text style={{ color: ok ? c.greenTx : c.redTx, fontSize: 14, fontWeight: '700', minWidth: 56 }}>{ok ? t('정상') : t('실패')}</Text>
      <Text style={{ color: c.text, fontSize: 14, fontWeight: '600' }}>{label}</Text>
      <Text style={{ color: c.muted, fontSize: 13 }}>{detail}</Text>
    </View>
  );
  const r = res?.r;
  const online = !!r && r.ping.ok && r.dns.ok;

  return (
    <View>
      <H2>{t('인터넷 확인')}</H2>
      <Desc>{t('로봇 PC 에서 인터넷이 되는지 확인합니다. 누를 때만 로봇이 외부 주소로 ping 을 보내고 도메인 이름을 조회합니다(몇 초 걸립니다).')}</Desc>
      {!connected ? (
        <Text style={{ color: c.amber, marginBottom: 12 }}>{t('로봇에 연결되어 있지 않습니다')}</Text>
      ) : (
        <View style={{ gap: 10, alignItems: 'flex-start' }}>
          <SBtn kind="primary" icon="wifi" label={busy ? t('확인 중…') : t('인터넷 확인')} onPress={check} disabled={busy} />
          {!!err && <Text style={{ color: c.redTx, fontSize: 13 }}>{err}</Text>}
          {r && (
            <View style={{ gap: 6 }}>
              <Text style={{ color: online ? c.greenTx : c.redTx, fontSize: 15, fontWeight: '800' }}>
                {online ? t('인터넷 연결됨') : r.ping.ok ? t('회선은 되지만 이름 조회(DNS)가 안 됩니다') : t('인터넷에 연결되지 않았습니다')}
              </Text>
              {line(r.ping.ok, `ping ${r.target}`, r.ping.rtt_ms != null ? `${r.ping.rtt_ms.toFixed(1)} ms` : '')}
              {line(r.dns.ok, 'DNS', r.host)}
              <Text style={{ color: c.dim, fontSize: 12 }}>{t('확인 시각')} {res.at.toLocaleTimeString()}</Text>
            </View>
          )}
        </View>
      )}
    </View>
  );
}

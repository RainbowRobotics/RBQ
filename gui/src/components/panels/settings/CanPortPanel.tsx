import { useEffect, useRef, useState } from 'react';
import { View, Text } from 'react-native';
import { useTheme } from '@/theme';
import { useRobot } from '@/store/robot';
import { useFeatureCanFd } from '@/store/capability';
import { actions } from '@/lib/rest';
import { useCompactH } from '@/lib/layout';
import { Toggle, Select } from '@/components/ui/controls';
import { H2, Desc, TRow, EditField, SBtn, S } from './common';
import {
  normalizeCanPort, formOf, canPutBody, parseCanId, parseCanData, hex2, canIdText, bitrateText,
  CAN_BITRATES, CAN_DBITRATES, CAN_FORM_DEFAULT, type CanPortState, type CanPortForm, type CanFrameRow,
} from '@/lib/canPort';
import { t } from '@/lib/i18n';

const REJECT = ['', '값이 올바르지 않습니다', '로봇 팔이 연결되어 있어 켤 수 없습니다 — 팔을 분리한 뒤 다시 시도하세요', '포트를 올리지 못했습니다 — 로봇 로그를 확인하세요'];
const BUS = ['정상', '오류가 늘고 있습니다 — 선·종단 저항·속도를 확인하세요', '오류가 많습니다 — 선·종단 저항·속도를 확인하세요', '통신 끊김(bus-off) — 선·종단 저항·속도를 확인하세요'];
const SHOWN_FRAMES = 12;

export function CanPortPanel() {
  const { c, fonts } = useTheme();
  const ip = useRobot((s) => s.ip);
  const isMine = useRobot((s) => s.isMine);
  const canFd = useFeatureCanFd();
  const compact = useCompactH();
  const [st, setSt] = useState<CanPortState | null>(null);
  const [frames, setFrames] = useState<CanFrameRow[]>([]);
  const [form, setForm] = useState<CanPortForm>(CAN_FORM_DEFAULT);
  const [msg, setMsg] = useState('');
  const [msgOk, setMsgOk] = useState(false);
  const [busy, setBusy] = useState(false);
  const [sid, setSid] = useState('123');
  const [sdata, setSdata] = useState('01 02 03 04');
  const [eff, setEff] = useState(false);
  const [sfd, setSfd] = useState(false);
  const [brs, setBrs] = useState(false);
  const formLoaded = useRef(false);

  const say = (text: string, ok: boolean) => { setMsg(text); setMsgOk(ok); };
  const read = async (toForm: boolean): Promise<CanPortState | null> => {
    const r = normalizeCanPort(await actions.canPort(ip));
    if (!r) return null;
    setSt(r.st);
    setFrames(r.frames ?? []);
    if (toForm || !formLoaded.current) { setForm(formOf(r.st)); formLoaded.current = true; }
    return r.st;
  };
  useEffect(() => {
    if (!canFd) return;
    let alive = true;
    const tick = () => { read(false).catch(() => { if (alive) setSt(null); }); };
    tick();
    const id = setInterval(tick, 1000);
    return () => { alive = false; clearInterval(id); };
  }, [ip, canFd]); // eslint-disable-line react-hooks/exhaustive-deps

  const apply = async (enabled: boolean, done: string) => {
    setBusy(true);
    try {
      await actions.canPortSet(ip, canPutBody(enabled, form));
      let now: CanPortState | null = null;
      for (let i = 0; i < 12; ++i) {
        await new Promise((r) => setTimeout(r, 400));
        now = await read(false);
        if (now && !now.pending) break;
      }
      if (!now || now.pending) say(t('로봇이 응답하지 않습니다'), false);
      else if (now.reject !== 0) say(t(REJECT[now.reject] ?? REJECT[1]), false);
      else { setForm(formOf(now)); say(t(done), true); }
    } catch { say(t('적용 실패'), false); }
    setBusy(false);
  };
  const send = async () => {
    const id = parseCanId(sid, eff);
    const data = parseCanData(sdata, sfd);
    if (id === null) { say(t(eff ? 'ID 는 16진수 0~1FFFFFFF 입니다' : 'ID 는 16진수 0~7FF 입니다'), false); return; }
    if (data === null) { say(t(sfd ? '데이터는 16진수 바이트로, 0~8·12·16·20·24·32·48·64개만 됩니다' : '데이터는 16진수 바이트로, 8개까지입니다'), false); return; }
    try {
      await actions.canPortSend(ip, { id, data, eff, fd: sfd, brs: sfd && brs });
      say('', true);
      read(false).catch(() => {});
    } catch { say(t('보내지 못했습니다'), false); }
  };

  if (!canFd) {
    return (
      <>
        <H2>{t('외부 CAN 포트')}</H2>
        <Desc>{t('이 로봇에서는 쓸 수 없습니다 (CAN FD 기체 전용)')}</Desc>
      </>
    );
  }
  const on = !!st?.enabled;
  const set = <K extends keyof CanPortForm>(k: K) => (v: CanPortForm[K]) => setForm((p) => ({ ...p, [k]: v }));
  const dim = { opacity: on ? 1 : 0.4 } as const;
  const dot = !on ? c.dim : st!.busState === 0 && st!.linkOk ? c.green : st!.busState >= 3 || !st!.linkOk ? c.red : c.amber;
  const speed = st ? (st.fd ? `${bitrateText(st.bitrate)} / ${bitrateText(st.dbitrate)} CAN FD` : `${bitrateText(st.bitrate)} · ${t('고전 CAN')}`) : '';
  const stat = !st ? t('읽기 실패 — 로봇 연결 확인') : !on ? t('꺼져 있습니다 — 켠 뒤에 점검할 수 있습니다')
    : !st.linkOk ? t(REJECT[3]) : st.busState === 0 ? `${t('정상')} · ${speed}` : t(BUS[st.busState] ?? BUS[3]);
  const col = compact ? { width: '100%' as const } : { width: '48%' as const, flexGrow: 0 };
  const cell = (label: string, v: number, bad = false) => (
    <View style={{ width: '31%', borderWidth: 1, borderColor: c.line2, borderRadius: 8, paddingHorizontal: 10, paddingVertical: 7 }}>
      <Text style={{ color: c.muted, fontSize: 11 }}>{t(label)}</Text>
      <Text style={{ color: bad ? c.redTx : c.text, fontSize: 14, fontFamily: fonts.mono }}>{on ? v : 0}</Text>
    </View>
  );

  return (
    <View style={{ flexDirection: 'row', flexWrap: 'wrap', justifyContent: 'space-between', rowGap: 24 }}>
      <View style={col}>
        <View style={{ flexDirection: 'row', alignItems: 'center', gap: 10, marginBottom: 3 }}>
          <H2>{t('외부 CAN 포트')}</H2>
          <Toggle value={on} disabled={busy || !st} onChange={(v) => apply(v, v ? '켰습니다' : '껐습니다 — 포트를 로봇 팔 전용으로 되돌렸습니다')} />
          <Text style={{ color: c.muted, fontSize: 12 }}>{t(on ? '켜짐' : '꺼짐 — 로봇 팔 전용')}</Text>
        </View>
        <Desc>{t('로봇 바깥으로 나온 CAN 포트에 직접 CAN 장비를 붙여 쓸 수 있습니다. 켜 두는 동안에는 로봇 팔을 쓸 수 없습니다.')}</Desc>
        <View style={dim} pointerEvents={on ? 'auto' : 'none'}>
          <TRow nm={t('속도')} sub={t('붙인 장비와 같은 값이어야 합니다')} right={
            <Select value={form.bitrate} onChange={set('bitrate')} options={CAN_BITRATES.map((b) => ({ key: b, label: bitrateText(b) }))} />} />
          <TRow nm="CAN FD" sub={t('장비가 CAN FD 를 쓸 때만 켭니다')} right={<Toggle value={form.fd} onChange={set('fd')} />} />
          <View style={{ opacity: form.fd ? 1 : 0.4 }} pointerEvents={form.fd ? 'auto' : 'none'}>
            <TRow nm={t('데이터 속도')} sub={t('CAN FD 의 데이터 구간 속도')} right={
              <Select value={form.dbitrate} onChange={set('dbitrate')} options={CAN_DBITRATES.map((b) => ({ key: b, label: bitrateText(b) }))} />} />
          </View>
          <TRow nm={t('자동 복귀')} sub={t('통신이 끊기면(bus-off) 0.1초 뒤 스스로 다시 붙습니다')} right={<Toggle value={form.restart} onChange={set('restart')} />} />
          <View style={S.actions}>
            <SBtn kind="ghost" icon="download" label={t('다시 읽기')} onPress={() => { read(true).then(() => say('', true)).catch(() => say(t('읽기 실패 — 로봇 연결 확인'), false)); }} />
            <SBtn kind="primary" icon="save" label={t('적용')} disabled={busy} onPress={() => apply(true, '적용됨 (로봇 값으로 재확인)')} />
          </View>
        </View>
        {msg ? <Text style={{ color: msgOk ? c.greenTx : c.amber, fontSize: 11, marginTop: 10 }}>{msg}</Text> : null}
        <View style={[S.note, { borderColor: c.line, marginTop: 14, marginBottom: 0 }]}>
          <Text style={{ color: c.muted, fontSize: 12 }}>{t('스위치는 누르는 즉시 로봇에 걸립니다. 속도 같은 값은 고친 뒤 [적용]을 눌러야 걸립니다. 모두 로봇에 저장되어 다시 켜도 그대로 올라오고, 바꾸는 동안 포트가 1초쯤 끊깁니다.')}</Text>
        </View>
      </View>

      {isMine && (
        <View style={col}>
          <H2>{t('연결 점검')}</H2>
          <Desc>{t('선과 속도가 맞는지 확인합니다. 시험 프레임을 보내고 장비가 보내는 프레임을 봅니다.')}</Desc>
          <View style={S.statusline}>
            <View style={[S.sdot, { backgroundColor: dot }]} />
            <Text style={{ color: c.text, fontSize: 13, flex: 1 }}>{stat}</Text>
          </View>
          <View style={[{ flexDirection: 'row', flexWrap: 'wrap', justifyContent: 'space-between', rowGap: 8, marginBottom: 16 }, dim]}>
            {cell('받은 프레임', st?.rx ?? 0)}
            {cell('보낸 프레임', st?.tx ?? 0)}
            {cell('오류 프레임', st?.err ?? 0)}
            {cell('송신 오류 수', st?.tec ?? 0, (st?.tec ?? 0) >= 128)}
            {cell('수신 오류 수', st?.rec ?? 0, (st?.rec ?? 0) >= 128)}
            {cell('버린 프레임', (st?.rxDropped ?? 0) + (st?.txDropped ?? 0))}
          </View>
          <View style={dim} pointerEvents={on ? 'auto' : 'none'}>
            <Text style={{ color: c.muted, fontSize: 12, fontWeight: '600', marginBottom: 8 }}>{t('시험 프레임 보내기')}</Text>
            <View style={S.row3}>
              <View style={{ width: 110 }}><EditField label={t('ID (16진수)')} value={sid} onChangeText={setSid} onSubmit={send} /></View>
              <EditField label={t('데이터 (16진수)')} value={sdata} onChangeText={setSdata} onSubmit={send} />
            </View>
            <TRow nm={t('29비트 ID')} sub={t('확장 ID 를 쓰는 장비')} right={<Toggle value={eff} onChange={setEff} />} />
            {st?.fd ? <TRow nm={t('CAN FD 프레임')} sub={t('8바이트를 넘는 데이터')} right={<Toggle value={sfd} onChange={setSfd} />} /> : null}
            {st?.fd && sfd ? <TRow nm={t('데이터 구간 빠르게(BRS)')} sub={t('데이터 속도로 보냅니다')} right={<Toggle value={brs} onChange={setBrs} />} /> : null}
            <View style={[S.actions, { marginTop: 10, marginBottom: 16 }]}>
              <SBtn kind="primary" icon="upload" label={t('보내기')} onPress={send} />
            </View>
            <Text style={{ color: c.muted, fontSize: 12, fontWeight: '600', marginBottom: 8 }}>{t('최근 프레임')}</Text>
            <View style={{ borderWidth: 1, borderColor: c.line2, borderRadius: 8, backgroundColor: c.panel2, paddingHorizontal: 10, paddingVertical: 8, minHeight: 60 }}>
              {frames.length === 0
                ? <Text style={{ color: c.dim, fontSize: 12 }}>{t('프레임이 없습니다')}</Text>
                : frames.slice(-SHOWN_FRAMES).reverse().map((f, i) => (
                  <Text key={`${f.tMs}-${i}`} numberOfLines={1} style={{ color: f.tx ? c.cyanTx : c.text, fontSize: 12, fontFamily: fonts.mono }}>
                    {`${new Date(f.tMs).toTimeString().slice(0, 8)}.${String(f.tMs % 1000).padStart(3, '0')}  ${f.tx ? 'tx' : 'rx'}  ${canIdText(f.id, f.eff)}  [${f.data.length}]  ${f.data.map(hex2).join(' ')}`}
                  </Text>
                ))}
            </View>
          </View>
        </View>
      )}
    </View>
  );
}

import { useEffect, useState } from 'react';
import { View, Text, TextInput, useWindowDimensions } from 'react-native';
import { useTheme } from '@/theme';
import { Tappable } from '@/components/anim';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { Modal } from '@/components/ui/overlays';
import { useRobot } from '@/store/robot';
import { useFeatures } from '@/store/capability';
import { useSettings } from '@/store/settings';
import { hasOptionOrFeature, payloadSlotFilters } from '@/modules/registry';
import { actions, rest } from '@/lib/rest';
import {
  toRows, toggleRow, nudgeRow, patchRow, combine, limitOf, applyServerLimits, exceedsTotal,
  PAYLOAD_LIMITS, type Axis, type PayloadRow,
} from '@/lib/payload';
import { stackOf, restack, defaultCom, type StackOpts, type LivoxModel } from '@/lib/mountTf';
import { H2, Desc, SBtn, S } from './common';
import { inputVFix } from '@/components/ui/controls';
import { RobotTfSection, readLivoxModels } from './RobotTfSection';
import { PayloadPreview3D } from '@/components/PayloadPreview3D';
import { t } from '@/lib/i18n';

const FIELDS: { k: 'mass' | Axis; label: string; color: string }[] = [
  { k: 'mass', label: 'Mass:', color: '#ef6c00' },
  { k: 'x', label: 'X:', color: '#e8443b' },
  { k: 'y', label: 'Y:', color: '#4caf50' },
  { k: 'z', label: 'Z:', color: '#4a9fe0' },
];
const STEPS = [0.001, 0.01, 0.1, 1];
const TWO_COL_MIN = 900;
const HELP_LINES = [
  '로봇에 장착한 payload 의 질량과 무게중심(CoM)을 등록합니다. 등록값은 보행 동역학(몸통 기준 위치·힘 배분)에 반영됩니다.',
  '정확한 사양을 모르더라도 대략적인 질량과 무게중심 높이(Z)는 입력하기를 권장합니다. 근사값만으로도 보행 안정성이 크게 좋아지며, 비워 두는 것이 가장 불리합니다.',
  '질량·무게중심을 바꾼 뒤에는 무게 중심 보정(ZMP)을 다시 수행하기를 권장합니다. 보정값은 현재 payload 상태 기준으로 저장되므로 적재물이 바뀌면 이전 보정이 맞지 않습니다.',
];

export function PayloadPanel() {
  const { c, fonts, radius } = useTheme();
  const { width } = useWindowDimensions();
  const twoCol = width >= TWO_COL_MIN;
  const ip = useRobot((s) => s.ip);
  const conn = useRobot((s) => s.conn);
  const filter = useFeatures((s) => payloadSlotFilters.find((f) => hasOptionOrFeature(s.features, f.option, f.feature)));
  const keep = filter?.keep;
  const [rows, setRows] = useState<PayloadRow[]>([]);
  const [fixedRows, setFixedRows] = useState<PayloadRow[]>([]);
  const [sel, setSel] = useState(-1);
  const [step, setStep] = useState(0.01);
  const [msg, setMsg] = useState('');
  const [confirm, setConfirm] = useState(false);
  const [legacyOnly, setLegacyOnly] = useState(false);
  const [help, setHelp] = useState(false);
  const [tfOpen, setTfOpen] = useState(false);
  const [edit, setEdit] = useState<{ k: 'mass' | Axis; text: string } | null>(null);
  const [opts, setOpts] = useState<StackOpts>({ version: 'v3' });
  const canFd = useFeatures((s) => (s.features ? !!s.features.can_fd : null));
  useEffect(() => { if (canFd != null) setOpts({ version: canFd ? 'v3' : 'v12' }); else setTfOpen(false); }, [canFd]);
  const [models, setModels] = useState<Record<number, LivoxModel>>({ 11: 'mid360', 12: 'mid360' });
  const level = useSettings((s) => s.accessLevel);
  useEffect(() => {
    if (level < 2 || conn !== 'connected') return;
    let live = true;
    readLivoxModels(ip).then((m) => { if (live) setModels(m); }).catch(() => {});
    return () => { live = false; };
  }, [level, conn, ip]);

  const load = () =>
    rest.payload(ip).then((r) => {
      applyServerLimits(r.limits);
      if (!r.slots) { setLegacyOnly(true); setRows([]); setFixedRows([]); setMsg(t('구버전 로봇 — 13슬롯 미지원')); return true; }
      setLegacyOnly(false);
      setEdit(null);
      setRows(toRows(r.slots, keep));
      setFixedRows(keep ? toRows(r.slots, (id) => !keep(id)).filter((x) => x.enabled) : []);
      setMsg('');
      return true;
    }).catch(() => false);
  const read = async () => { if (!(await load())) { setRows([]); setMsg(t('읽기 실패 — 로봇 연결 확인')); } };
  useEffect(() => { if (conn === 'connected') read(); }, [conn, ip, keep]); // eslint-disable-line react-hooks/exhaustive-deps

  const toggle = (id: number) => {
    setRows((rs) => {
      const next = toggleRow(rs, id);
      const n = stackOf(next, opts);
      let out = restack(next, stackOf(rs, opts), n);
      const was = rs.find((r) => r.id === id), now = out.find((r) => r.id === id);
      if (was && now && !was.enabled && now.enabled && Math.abs(now.z - now.defaultZ) < 1e-9) {
        out = patchRow(out, id, { z: Math.round(defaultCom(now, n)[2] * 1e4) / 1e4 });
      }
      return out;
    });
    setSel(id);
  };
  const boxes = stackOf(rows, opts);
  const nudge = (id: number, k: Axis | 'mass', d: number) => {
    setEdit(null);
    setRows((rs) => nudgeRow(rs, id, k, d));
  };
  const inRange = (k: 'mass' | Axis, n: number) =>
    k === 'mass' ? n >= PAYLOAD_LIMITS.massMin && n <= PAYLOAD_LIMITS.massMax
                 : Math.abs(n) <= limitOf(k);

  const apply = async () => {
    try {
      await actions.setPayloadSlots(ip, rows);
      setMsg(await load() ? t('적용됨 (로봇 값으로 재확인)') : t('적용됨 — 로봇 값을 다시 읽지 못했습니다'));
    } catch { setMsg(t('적용 실패 — 허용 범위 초과이거나 연결 끊김')); }
  };

  const total = combine([...rows, ...fixedRows]);
  const totalOver = exceedsTotal(total.mass);
  const selRow = rows.find((r) => r.id === sel) ?? rows[0] ?? null;
  const selId = selRow?.id ?? -1;
  useEffect(() => { setEdit(null); }, [selId]);
  const num = (v: number) => v.toFixed(3).replace(/\.?0+$/, '') || '0';
  const mounted = rows.filter((r) => r.enabled).length;

  const view3d = (
    <PayloadPreview3D rows={rows} total={total.mass > 1e-3 ? total : null} selectedId={selId}
      onSelect={setSel}
      onMove={(id, k, v) => setRows((rs) => patchRow(rs, id, { [k]: v }))}
      height={twoCol ? 300 : 260}
      mount={{ boxes, livox: { front: models[11] ?? 'mid360', rear: models[12] ?? 'mid360' } }} />
  );

  const mountRow = (
    <View style={{ borderWidth: 1, borderColor: c.line, borderRadius: radius.sm, padding: 10, marginTop: 10, gap: 8 }}>
      <Text style={{ color: c.muted, fontSize: 11 }}>
        {t('로봇 버전')} {opts.version === 'v3' ? t('3 (통신 모듈 내장)') : t('1·2 (통신 모듈 밖)')}
      </Text>
    </View>
  );

  const slotList = (
    <>
      <Text style={{ color: c.muted, fontSize: 11, marginBottom: 4 }}>
        {t('슬롯')} ({mounted}/{rows.length || 13})
      </Text>
      {rows.map((r) => {
        const picked = r.id === selId;
        return (
          <Tappable key={r.id} onPress={() => setSel(r.id)}
            style={{
              flexDirection: 'row', alignItems: 'center', gap: 8, height: 30, paddingHorizontal: 8,
              borderWidth: 1, borderColor: picked ? c.accent : c.line, borderRadius: radius.sm,
              marginBottom: 4, backgroundColor: picked ? c.elev : 'transparent',
            }}>
            <Tappable onPress={() => toggle(r.id)} hitSlop={8}
              style={{
                width: 17, height: 17, borderRadius: 4, borderWidth: 1,
                borderColor: r.enabled ? c.accent : c.line,
                backgroundColor: r.enabled ? c.accent : 'transparent',
                alignItems: 'center', justifyContent: 'center',
              }}>
              {r.enabled ? <Text style={{ color: c.onAccent, fontSize: 10, fontWeight: '700' }}>✓</Text> : null}
            </Tappable>
            <Text numberOfLines={1} style={{ flex: 1, color: r.enabled ? c.text : c.dim, fontSize: 11 }}>
              {r.isCustom ? '◻ ' : '● '}{r.label}
            </Text>
            <Text style={{ color: r.enabled ? c.text : c.dim, fontSize: 10, fontFamily: fonts.mono }}>
              {num(r.mass)} kg · ({num(r.x)}, {num(r.y)}, {num(r.z)})
            </Text>
          </Tappable>
        );
      })}
      {fixedRows.map((r) => (
        <View key={`fixed-${r.id}`} testID={`payload-fixed-${r.id}`}
          style={{ flexDirection: 'row', alignItems: 'center', gap: 8, height: 30, paddingHorizontal: 8,
                   borderWidth: 1, borderStyle: 'dashed', borderColor: c.line, borderRadius: radius.sm, marginBottom: 4 }}>
          <Text numberOfLines={1} style={{ flex: 1, color: c.muted, fontSize: 11 }}>
            {'● '}{filter?.autoLabel?.(r.id) ?? r.label} ({t('자동')})
          </Text>
          <Text style={{ color: c.muted, fontSize: 10, fontFamily: fonts.mono }}>
            {num(r.mass)} kg · ({num(r.x)}, {num(r.y)}, {num(r.z)})
          </Text>
        </View>
      ))}
    </>
  );

  const editor = selRow ? (
    <View style={{ borderWidth: 1, borderColor: c.accent, borderRadius: radius.sm, padding: 10, marginTop: 10 }}>
      <View style={{ flexDirection: 'row', alignItems: 'center', gap: 8, marginBottom: 6 }}>
        <Text numberOfLines={1} style={{ flex: 1, color: c.text, fontSize: 12, fontWeight: '700' }}>
          {selRow.label} <Text style={{ color: c.dim, fontSize: 10, fontFamily: fonts.mono }}>#{selRow.id} {selRow.name}</Text>
        </Text>
        <View style={{ flexDirection: 'row', alignItems: 'center', justifyContent: 'flex-end',
                       flexWrap: 'wrap', flexShrink: 1, gap: 6 }}>
          <Text style={{ color: c.muted, fontSize: 10 }}>{t('간격')}</Text>
          {STEPS.map((sv) => (
            <Tappable key={sv} onPress={() => setStep(sv)}
              style={{ paddingHorizontal: 7, height: 22, borderWidth: 1, borderRadius: radius.sm, alignItems: 'center', justifyContent: 'center',
                       borderColor: step === sv ? c.accent : c.line, backgroundColor: step === sv ? c.accent : 'transparent' }}>
              <Text style={{ color: step === sv ? c.onAccent : c.muted, fontSize: 10 }}>{sv}</Text>
            </Tappable>
          ))}
        </View>
      </View>
      {FIELDS.map(({ k, label, color }) => {
        const shown = edit?.k === k
          ? edit.text
          : (k === 'mass' ? num(selRow.mass) : selRow[k].toFixed(3));
        return (
          <View key={k} style={{ flexDirection: 'row', alignItems: 'center', gap: 8, marginBottom: 6 }}>
            <Text style={{ color, fontSize: 10, fontWeight: '700', width: 34 }}>{label}</Text>
            <Tappable onPress={() => nudge(selRow.id, k, -step)}
              style={{ width: 32, height: 28, borderWidth: 1, borderColor: c.line, borderRadius: radius.sm, alignItems: 'center', justifyContent: 'center' }}>
              <Text style={{ color: c.text, fontSize: 14, fontWeight: '700' }}>−</Text>
            </Tappable>
            <TextInput value={shown}
              onChangeText={(v) => {
                const n = parseFloat(v);
                if (Number.isFinite(n) && !inRange(k, n)) return;
                setEdit({ k, text: v });
                if (Number.isFinite(n)) setRows((rs) => patchRow(rs, selRow.id, { [k]: n }));
              }}
              onBlur={() => setEdit(null)}
              keyboardType="numbers-and-punctuation" autoCapitalize="none"
              style={[{ flex: 1, height: 28, borderWidth: 1, borderColor: c.line, borderRadius: radius.sm,
                        textAlign: 'center', backgroundColor: c.bg, color: c.text, fontSize: 11, fontFamily: fonts.mono }, inputVFix]} />
            <Tappable onPress={() => nudge(selRow.id, k, step)}
              style={{ width: 32, height: 28, borderWidth: 1, borderColor: c.line, borderRadius: radius.sm, alignItems: 'center', justifyContent: 'center' }}>
              <Text style={{ color: c.text, fontSize: 14, fontWeight: '700' }}>+</Text>
            </Tappable>
          </View>
        );
      })}
      <Text style={{ color: c.dim, fontSize: 9, textAlign: 'right' }}>
        {t('질량(Mass)')} {PAYLOAD_LIMITS.massMin}~{PAYLOAD_LIMITS.massMax} kg
        {' · '}{t('합계')} ≤{PAYLOAD_LIMITS.massTotalMax} kg
        {' · '}{t('무게중심(CoM)')} |X|≤{PAYLOAD_LIMITS.xMax} |Y|≤{PAYLOAD_LIMITS.yMax} |Z|≤{PAYLOAD_LIMITS.zMax} m
      </Text>
    </View>
  ) : (
    <Text style={{ color: c.dim, fontSize: 11, marginTop: 10 }}>
      {t('(로봇에서 슬롯을 읽어오면 여기서 편집합니다)')}
    </Text>
  );

  const actionsRow = (
    <>
      <View style={[S.actions, { justifyContent: 'flex-end', marginTop: 10 }]}>
        <SBtn kind="ghost" icon="download" label={t('페이로드 불러오기')} onPress={read} />
        <SBtn kind="primary" icon="save" label={t('페이로드 저장')} disabled={!rows.length || totalOver}
          onPress={() => setConfirm(true)} />
      </View>
      {totalOver ? (
        <Text style={{ color: c.redbright, fontSize: 11, textAlign: 'right', marginTop: 6 }}>
          {t('합계가 상한 {n} kg 을 넘습니다').replace('{n}', String(PAYLOAD_LIMITS.massTotalMax))}
        </Text>
      ) : msg ? <Text style={{ color: c.muted, fontSize: 11, textAlign: 'right', marginTop: 6 }}>{msg}</Text> : null}
    </>
  );

  const totalBox = (
    <View style={{ borderWidth: 1, borderColor: c.line2, borderRadius: radius.sm, padding: 10, marginTop: 10, backgroundColor: c.bg }}>
      <Text style={{ color: totalOver ? c.redbright : c.text, fontSize: 11, fontFamily: fonts.mono }}>
        <Text style={{ color: '#a855c7' }}>● </Text>
        {t('합계')} {num(total.mass)} kg
        {totalOver ? ` > ${PAYLOAD_LIMITS.massTotalMax} kg` : ''}
        {'   '}{t('무게중심')} ({num(total.x)}, {num(total.y)}, {num(total.z)}) m
      </Text>
    </View>
  );

  return (
    <>
      <View style={{ flexDirection: 'row', alignItems: 'center', gap: 10 }}>
        <H2>📦 {t('로봇 페이로드 설정')}</H2>
        <Tappable onPress={() => setHelp((v) => !v)} hitSlop={6}
          style={{ height: 22, paddingHorizontal: 9, borderRadius: 11, borderWidth: 1, marginBottom: 3,
                   alignItems: 'center', justifyContent: 'center',
                   borderColor: help ? c.accent : c.line, backgroundColor: c.elev }}>
          <Text style={{ color: help ? c.accent : c.muted, fontSize: 10.5 }}>{t('도움말')}</Text>
        </Tappable>
        {level >= 2 ? <View style={{ marginLeft: 'auto' }}><SBtn kind="ghost" icon="sliders" label={t('로봇 TF 설정')} onPress={() => setTfOpen(true)} disabled={canFd == null} /></View> : null}
      </View>
      <Desc>{t('적재물 13슬롯의 질량·무게중심 → 보행 동역학에 반영. 체크한 슬롯만 로봇에 적용됩니다.')}</Desc>
      {help ? (
        <View style={[S.note, { backgroundColor: c.elev, borderColor: c.line, marginTop: -6 }]}>
          <Text style={{ color: c.muted, fontSize: 10, fontWeight: '600', letterSpacing: 0.4, marginBottom: 6 }}>{t('PAYLOAD 설정 안내')}</Text>
          {HELP_LINES.map((s, i) => (
            <Text key={i} style={{ color: c.text, fontSize: 12, lineHeight: 18, marginBottom: i < HELP_LINES.length - 1 ? 6 : 0 }}>• {t(s)}</Text>
          ))}
        </View>
      ) : null}

      {legacyOnly ? (
        <Text style={{ color: c.dim, fontSize: 11, marginBottom: 10 }}>
          {t('이 로봇은 payload 슬롯 API가 없습니다. 로봇 소프트웨어를 갱신하세요.')}
        </Text>
      ) : null}

      {twoCol ? (
        <View style={{ flexDirection: 'row', gap: 16, alignItems: 'flex-start' }}>
          <View style={{ flex: 50 }}>{view3d}{mountRow}{editor}</View>
          <View style={{ flex: 50 }}>{slotList}{totalBox}{actionsRow}</View>
        </View>
      ) : (
        <>
          {view3d}
          {mountRow}
          <View style={{ height: 12 }} />
          {slotList}{editor}{totalBox}{actionsRow}
        </>
      )}

      {tfOpen && level >= 2 ? (
        <Modal onClose={() => setTfOpen(false)}>
          <View style={{ width: Math.min(width - 24, 720), padding: 18, borderWidth: 1, borderRadius: radius.lg,
                         backgroundColor: c.panel, borderColor: c.line }}>
            <RobotTfSection boxes={boxes} models={models} onModels={setModels} />
            <View style={[S.actions, { justifyContent: 'flex-end', marginTop: 12 }]}>
              <SBtn kind="ghost" icon="x" label={t('닫기')} onPress={() => setTfOpen(false)} />
            </View>
          </View>
        </Modal>
      ) : null}

      {confirm && (
        <ConfirmModal title={t('페이로드 저장')}
          message={`${t('장착')} ${mounted}${t('개')} · ${num(total.mass)} kg · ${t('무게중심')} (${num(total.x)}, ${num(total.y)}, ${num(total.z)}) m\n${t('체크 해제한 슬롯은 mass 0 으로 비워집니다. 저장 즉시 보행 동역학에 반영되며, 1~2초에 걸쳐 천천히 적용됩니다.')}\n\n${t('질량·무게중심을 바꾼 뒤에는 무게 중심 보정(ZMP)을 다시 수행하기를 권장합니다.')}`}
          confirmLabel={t('적용')} onConfirm={() => { setConfirm(false); apply(); }} onClose={() => setConfirm(false)} />
      )}
    </>
  );
}

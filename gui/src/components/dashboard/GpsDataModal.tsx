import { useEffect, useState } from 'react';
import { Text, View } from 'react-native';
import { RBLabelButton } from '@/rb/components/RBLabelButton';
import { RBTable, type TableColumn } from '@/rb/components/RBTable';
import { QcDialog } from '@/components/ptzqc/dialogs';
import { useTheme } from '@/theme';
import { rest, HttpError } from '@/lib/rest';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';
import {
  GGA_QUALITY, drpvaFields, parseGga, parseGst, parseInspvax, parseRmc,
  type GpsResp, type GpsSentenceType,
} from '@/lib/gpsSentences';

const POLL_MS = 1000;

type Row = { k: string; v: string; tone?: 'green' | 'amber' | 'red' };

const f = (v: number | null | undefined, digits: number, unit = '') => (v == null ? '—' : `${v.toFixed(digits)}${unit}`);
const s = (v: string | null | undefined) => v || '—';

function ggaRows(line: string): Row[] {
  const g = parseGga(line);
  const q = g.quality;
  const tone = q === 4 ? 'green' : q === 5 ? 'amber' : q === 0 ? 'red' : undefined;
  return [
    { k: t('시각(UTC)'), v: s(g.time) },
    { k: t('위도'), v: f(g.lat, 8, '°') },
    { k: t('경도'), v: f(g.lon, 8, '°') },
    { k: t('해 품질'), v: q == null ? '—' : `${q} · ${t(GGA_QUALITY[q] ?? '?')}`, tone },
    { k: t('위성 수'), v: g.sats == null ? '—' : String(g.sats) },
    { k: 'HDOP', v: f(g.hdop, 1) },
    { k: t('고도'), v: f(g.alt, 2, ' m') },
    { k: t('보정 나이'), v: f(g.age, 1, ' s') },
  ];
}
function rmcRows(line: string): Row[] {
  const r = parseRmc(line);
  return [
    { k: t('상태'), v: r.valid ? t('유효') : t('무효') },
    { k: t('속도'), v: f(r.speedKmh, 2, ' km/h') },
    { k: t('진행 방향'), v: f(r.course, 1, '°') },
    { k: t('날짜'), v: s(r.date) },
  ];
}
function gstRows(line: string): Row[] {
  const g = parseGst(line);
  return [
    { k: 'RMS', v: f(g.rms, 3) },
    { k: t('위도 표준편차'), v: f(g.latSd, 3, ' m') },
    { k: t('경도 표준편차'), v: f(g.lonSd, 3, ' m') },
    { k: t('고도 표준편차'), v: f(g.altSd, 3, ' m') },
  ];
}
function inspvaxRows(line: string): Row[] {
  const v = parseInspvax(line);
  const three = (a: number | null, b: number | null, c: number | null, d: number, u: string) =>
    `${f(a, d)} / ${f(b, d)} / ${f(c, d)}${u}`;
  return [
    { k: t('INS 상태'), v: s(v.insStatus) },
    { k: t('위치 유형'), v: s(v.posType) },
    { k: t('위도'), v: f(v.lat, 8, '°') },
    { k: t('경도'), v: f(v.lon, 8, '°') },
    { k: t('높이'), v: f(v.height, 3, ' m') },
    { k: t('지오이드 높이'), v: f(v.undulation, 3, ' m') },
    { k: t('속도 N / E / U'), v: three(v.vn, v.ve, v.vu, 3, ' m/s') },
    { k: 'Roll / Pitch / Heading', v: three(v.roll, v.pitch, v.azimuth, 2, '°') },
    { k: t('위치 표준편차 위도 / 경도 / 높이'), v: three(v.latSd, v.lonSd, v.heightSd, 3, ' m') },
    { k: t('속도 표준편차 N / E / U'), v: three(v.vnSd, v.veSd, v.vuSd, 3, ' m/s') },
    { k: t('자세 표준편차 R / P / H'), v: three(v.rollSd, v.pitchSd, v.azimuthSd, 2, '°') },
  ];
}
function drpvaRows(line: string): Row[] {
  return drpvaFields(line).map((v, i) => ({ k: `#${i + 1}`, v: v || '—' }));
}

const ROWS: Record<GpsSentenceType, (line: string) => Row[]> = {
  GGA: ggaRows, RMC: rmcRows, GST: gstRows, INSPVAXA: inspvaxRows, DRPVAA: drpvaRows,
};
const GROUPS: { title: string; types: GpsSentenceType[] }[] = [
  { title: 'NMEA', types: ['GGA', 'RMC', 'GST'] },
  { title: 'INS', types: ['INSPVAXA', 'DRPVAA'] },
];

function SentenceTable({ type, entry, raw }: { type: GpsSentenceType; entry?: { line: string; age_ms: number }; raw: boolean }) {
  const { c } = useTheme();
  const toneColor = { green: c.greenTx, amber: c.amber, red: c.redTx };
  const columns: TableColumn<Row>[] = [
    { fieldId: 'k', label: t('항목'), width: 220, render: (r) => r.k },
    { fieldId: 'v', label: t('값'), width: 300, render: (r) => (
      <Text style={{ color: r.tone ? toneColor[r.tone] : c.text, fontSize: 13, fontWeight: r.tone ? '700' : '500', fontVariant: ['tabular-nums'] }}>{r.v}</Text>
    ) },
  ];
  return (
    <View style={{ gap: 4 }}>
      <View style={{ flexDirection: 'row', alignItems: 'baseline', gap: 8 }}>
        <Text style={{ color: c.text, fontSize: 14, fontWeight: '700' }}>{type}</Text>
        <Text style={{ color: c.muted, fontSize: 12 }}>
          {entry ? t('마지막 수신 {n}초 전').replace('{n}', (entry.age_ms / 1000).toFixed(1)) : t('받은 적 없음')}
        </Text>
      </View>
      {type === 'DRPVAA' && entry && (
        <Text style={{ color: c.dim, fontSize: 12 }}>{t('필드 정의를 확인하지 못해 번호로만 보입니다')}</Text>
      )}
      {entry && <RBTable list={ROWS[type](entry.line)} columns={columns} hideThead />}
      {entry && raw && (
        <Text selectable style={{ color: c.muted, fontSize: 11, fontFamily: 'monospace' }}>{entry.line}</Text>
      )}
    </View>
  );
}

export function GpsDataModal({ onClose }: { onClose: () => void }) {
  const { c } = useTheme();
  const [data, setData] = useState<GpsResp | null>(null);
  const [err, setErr] = useState('');
  const [raw, setRaw] = useState(false);

  useEffect(() => {
    let alive = true;
    const load = () => {
      rest.gps('').then((r) => { if (alive) { setData(r); setErr(''); } })
        .catch((e: unknown) => {
          if (!alive) return;
          setErr(e instanceof HttpError && e.status === 404
            ? t('이 로봇 소프트웨어는 GPS 데이터를 지원하지 않습니다 — 로봇을 업데이트하세요')
            : restErrorText(e));
        });
    };
    load();
    const id = setInterval(load, POLL_MS);
    return () => { alive = false; clearInterval(id); };
  }, []);

  const sentences = data?.sentences ?? {};
  const none = data != null && Object.keys(sentences).length === 0;
  return (
    <QcDialog title={t('GPS 데이터')} onClose={onClose} width={620}
      footer={<>
        <RBLabelButton variant="outlined" onPress={() => setRaw((v) => !v)}>{raw ? t('원문 숨기기') : t('원문 보기')}</RBLabelButton>
        <RBLabelButton variant="brand" onPress={onClose}>{t('닫기')}</RBLabelButton>
      </>}>
      {!!err && <Text style={{ color: c.redTx, fontSize: 13 }}>{err}</Text>}
      {none && (
        <Text style={{ color: c.amber, fontSize: 13 }}>
          {t('수신기 문장을 받지 못했습니다 — HAL 설정 [GPS] ENABLED 와 수신기 연결을 확인하세요')}
        </Text>
      )}
      {GROUPS.map((g) => (
        <View key={g.title} style={{ gap: 12, marginTop: 4 }}>
          <Text style={{ color: c.text, fontSize: 16, fontWeight: '800' }}>{g.title}</Text>
          {g.types.map((type) => <SentenceTable key={type} type={type} entry={sentences[type]} raw={raw} />)}
        </View>
      ))}
    </QcDialog>
  );
}

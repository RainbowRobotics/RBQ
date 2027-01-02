import { View, Text, StyleSheet, Platform } from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { useDeviceBattery } from '@/lib/deviceBattery';
import { Popover } from '@/components/ui/overlays';
import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';
import { useFeatureCanFd } from '@/store/capability';
import { chargeView, packViews, TAIL_MAX_MIN, type ChargeIssue, type PackView } from '@/lib/charge';
import { EDGE } from '@/lib/layout';
import { isDesktop } from '@/lib/desktopBridge';
import { useRb } from '@/rb/theme';
import { useTheme } from '@/theme';
import { RBBattery } from '@/rb/components/RBBattery';
import { t } from '@/lib/i18n';

export function Battery({ pct, label, charging = false }: {
  pct: number | null; label?: string; charging?: boolean;
  dense?: boolean;
}) {
  const { c } = useRb();
  const { fonts } = useTheme();
  const has = pct != null;
  const v = has ? Math.max(0, Math.min(100, Math.round(pct))) : undefined;
  return (
    <View style={styles.row} accessibilityLabel={`${label ?? ''} ${has ? `${v}%` : '—'}`}>
      {label ? <Text style={[styles.label, { color: c('fg-subtler') }]}>{label}</Text> : null}
      <RBBattery size="md" percent={v} status={has ? undefined : 'empty'} charging={charging && has && (v ?? 0) < 100} />
      <Text style={[styles.num, { fontFamily: fonts.ui, color: !has ? c('fg-subtlest') : (v ?? 0) < 25 ? c('fg-danger') : c('fg-default') }]}>{has ? `${v}%` : '—'}</Text>
    </View>
  );
}

export function DeviceBattery(_: { dense?: boolean } = {}) {
  const batt = useDeviceBattery();
  if (!batt) return null;
  const label = isDesktop() ? 'PC' : Platform.OS === 'web' ? t('기기') : t('패드');
  return <Battery pct={batt.pct} label={label} charging={batt.charging} />;
}

const dur = (min: number) => {
  const h = Math.floor(min / 60), m = min % 60;
  return h > 0 ? t('{h}시간 {m}분').replace('{h}', String(h)).replace('{m}', String(m)) : t('{m}분').replace('{m}', String(Math.max(1, m)));
};

const issueText = (k: ChargeIssue) =>
  k === 'no-current' ? t('충전기가 연결됐지만 충전 전류가 들어오지 않습니다. 충전 단자와 충전기를 확인하세요.')
    : k === 'one-pack' ? t('배터리 팩이 1개만 인식됩니다. 충전이 두 배 오래 걸립니다.')
    : t('배터리 팩이 인식되지 않습니다.');

type Cell = { text: string; color?: string };

export function BatteryPopover({ onClose }: { onClose: () => void }) {
  const { c: rc } = useRb();
  const { c, fonts } = useTheme();
  const insets = useSafeAreaInsets();
  const on = useRobot((st) => st.conn) === 'connected';
  const pct = useRobot((st) => st.battPct);
  const volt = useRobot((st) => st.battV);
  const fd = useFeatureCanFd();
  const pdu = useTelemetry((st) => st.pdu);
  const packAvg = useTelemetry((st) => st.packAvg);
  const railAvg = useTelemetry((st) => st.chargeAvg);
  const plugSince = useTelemetry((st) => st.plugSince);
  const v = chargeView({ fd, pdu, pct, packAvg, railAvg, plugSince, now: Date.now() });
  const packs = useTelemetry((st) => st.robot?.battery.packs);
  const summary = !on ? t('연결 안 됨') : v.to80Min != null ? t('충전 중 · 80%까지 약 {t}').replace('{t}', dur(v.to80Min)) : null;
  const tail = on && v.tail && pct != null ? (pct < 80 ? t('80% 이후 완충까지는 충전기에 따라 최대 약 {t} 더 걸립니다.') : t('80%를 넘으면 느려집니다. 완충까지 충전기에 따라 최대 약 {t} 걸립니다.')).replace('{t}', dur(TAIL_MAX_MIN)) : null;
  const lr = packViews(pdu, packs, v.charging);
  const show = (x: number | null, f: (n: number) => string): Cell => ({ text: x != null ? f(x) : '—' });
  const pctCell = (x: number | null): Cell => ({ ...show(x, (n) => `${Math.round(n)}%`), color: x != null && x < 25 ? rc('fg-danger') : undefined });
  const packState = (x: PackView): Cell => !x.detected ? { text: t('인식 안 됨'), color: c.amberTx }
    : x.state === 'charging' ? { text: t('충전 중'), color: c.greenTx } : { text: x.state === 'full' ? t('완충') : x.state === 'not-charging' ? t('충전 안 함') : t('사용 중') };
  const rows: { nm: string; cells: Cell[] }[] = !on ? [] : fd ? [
    { nm: t('잔량'), cells: lr.map((x) => pctCell(x.pct)) },
    { nm: t('상태'), cells: lr.map(packState) },
    { nm: t('전압'), cells: lr.map((x) => show(x.volt, (n) => `${n.toFixed(1)} V`)) },
    { nm: t('전류'), cells: lr.map((x) => show(x.amps, (n) => `${n > 0.05 ? '+' : n < -0.05 ? '−' : ''}${Math.abs(n).toFixed(1)} A`)) },
    { nm: t('온도'), cells: lr.map((x) => show(x.temp, (n) => `${n} °C`)) },
  ] : [
    { nm: t('잔량'), cells: [pctCell(pct)] },
    { nm: t('상태'), cells: [v.charging ? { text: t('충전 중'), color: c.greenTx } : { text: pct != null && pct >= 100 ? t('완충') : t('충전 안 함') }] },
    { nm: t('전압'), cells: [show(volt > 0 ? volt : null, (n) => `${n.toFixed(1)} V`)] },
  ];
  const pos = Platform.OS !== 'web' ? { right: EDGE + insets.right, top: 56 } : { right: 0, top: 52 };
  return (
    <Popover onClose={onClose} style={[pos, { width: 344 }]}>
      <View style={styles.block}>
        <View style={styles.tr}>
          <Text numberOfLines={1} style={[styles.th, { color: c.text, fontSize: 13, fontWeight: '700' }]}>{t('로봇 배터리')}</Text>
          {on && fd && [t('왼쪽'), t('오른쪽')].map((h) => <Text key={h} style={[styles.td, { color: c.muted, fontSize: 11.5, fontWeight: '700' }]}>{h}</Text>)}
        </View>
        {rows.map((r) => (
          <View key={r.nm} style={[styles.tr, { borderTopWidth: 1, borderColor: c.line2 }]}>
            <Text style={[styles.th, { color: c.muted }]}>{r.nm}</Text>
            {r.cells.map((x, i) => <Text key={i} numberOfLines={1} style={[styles.td, { color: x.color ?? c.text, fontFamily: r.nm === t('상태') ? fonts.ui : fonts.mono }]}>{x.text}</Text>)}
          </View>
        ))}
        {summary ? <Text style={{ color: on ? c.greenTx : c.muted, fontSize: 12.5, fontWeight: '600', marginTop: 4 }}>{summary}</Text> : null}
        {tail ? <Text style={{ color: c.muted, fontSize: 11.5, lineHeight: 16 }}>{tail}</Text> : null}
      </View>
      {on && v.issues.map((k) => (
        <Text key={k} style={[styles.issue, { color: c.amberTx, borderColor: c.line2 }]}>{issueText(k)}</Text>
      ))}
    </Popover>
  );
}

const styles = StyleSheet.create({
  block: { paddingHorizontal: 10, paddingVertical: 8, gap: 3 },
  tr: { flexDirection: 'row', alignItems: 'center', minHeight: 28 },
  th: { width: 100, fontSize: 12 },
  td: { flex: 1, textAlign: 'right', fontSize: 13, fontWeight: '600' },
  issue: { fontSize: 12, fontWeight: '600', lineHeight: 17, paddingHorizontal: 10, paddingVertical: 8, borderTopWidth: 1 },
  row: { flexDirection: 'row', alignItems: 'center', gap: 4 },
  label: { fontSize: 13, fontWeight: '700', letterSpacing: 0.3 },
  num: { fontSize: 13, fontWeight: '700', letterSpacing: 0.3, fontVariant: ['tabular-nums'], includeFontPadding: false },
});

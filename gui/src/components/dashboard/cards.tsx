import { createContext, useContext, useState } from 'react';
import { View, Text, StyleSheet, ScrollView, type TextStyle } from 'react-native';
import { LinearGradient } from 'expo-linear-gradient';
import Animated, { FadeIn } from 'react-native-reanimated';
import { useTheme } from '@/theme';
import { Icon, type IconName } from '@/components/Icon';
import { t } from '@/lib/i18n';
import { useCompactH } from '@/lib/layout';
import { useDashType } from '@/lib/dashType';

export const NUM = (fontSize: number, color: string, fontWeight: '500' | '600' = '500'): TextStyle =>
  ({ fontSize, color, fontWeight, fontVariant: ['tabular-nums'] });

export const CardGrid = createContext(false);
const WIDE_MIN = 440;

export function Card({ i, icon, title, badge, wide, children }: {
  i: number; icon: IconName; title: string; wide?: boolean; badge?: { kind: 'ok' | 'warn' | 'chg'; text: string }; children: React.ReactNode;
}) {
  const { c, radius } = useTheme();
  const compact = useCompactH();
  const grid = useContext(CardGrid);
  const [w, setW] = useState(WIDE_MIN);
  const narrow = wide && w < WIDE_MIN;
  const ty = useDashType();
  const bc = badge?.kind === 'warn' ? { bg: 'rgba(240,136,62,0.16)', fg: c.amberTx }
    : badge?.kind === 'chg' ? { bg: 'rgba(77,156,245,0.14)', fg: c.accent2 }
    : { bg: 'rgba(63,185,80,0.14)', fg: c.greenTx };
  return (
    <Animated.View entering={FadeIn.delay(i * 45).duration(220)} style={grid || compact ? undefined : ds.cardWrapFit}
      onLayout={wide ? (e) => setW(e.nativeEvent.layout.width) : undefined}>
      <LinearGradient colors={[c.cardA, c.cardB]} style={[ds.card, grid || compact ? null : ds.cardFit, { borderColor: c.line, borderRadius: radius.lg }]}>
        <View style={ds.cardH}>
          <Icon name={icon} size={16} color={c.accent2} />
          <Text style={{ color: c.muted, fontSize: ty.title, fontWeight: '700' }}>{title}</Text>
          {badge && (
            <View style={[ds.badge, { backgroundColor: bc.bg }]}>
              <Text style={{ color: bc.fg, fontSize: ty.badge, fontWeight: '600' }}>{badge.text}</Text>
            </View>
          )}
        </View>
        {narrow ? <ScrollView horizontal><View style={{ width: 480 }}>{children}</View></ScrollView> : <View>{children}</View>}
      </LinearGradient>
    </Animated.View>
  );
}

export function KV({ k, v, tone }: { k: string; v: string; tone?: 'green' | 'amber' | 'red' }) {
  const { c } = useTheme();
  const ty = useDashType();
  const col = tone === 'green' ? c.greenTx2 : tone === 'red' ? c.redTx : tone === 'amber' ? c.amber : c.text;
  return (
    <View style={ds.kv}>
      <Text style={{ color: c.muted, fontSize: ty.body, fontWeight: '500' }}>{k}</Text>
      <Text style={NUM(ty.body, col, '600')}>{v}</Text>
    </View>
  );
}

export function SRow({ nm, ok, offText, fault }: { nm: string; ok: boolean; offText?: string; fault?: boolean }) {
  const { c } = useTheme();
  const dot = ok ? c.green : offText && !fault ? c.dim : c.red;
  const tx = ok ? c.greenTx2 : offText && !fault ? c.dim : c.redTx;
  const ty = useDashType();
  return (
    <View style={ds.sRow}>
      <View style={[ds.sDot, { backgroundColor: dot }]} />
      <Text style={{ color: c.text, fontSize: ty.body, fontWeight: '500' }}>{nm}</Text>
      <Text style={[NUM(ty.body, tx, '600'), { marginLeft: 'auto' }]}>{ok ? t('정상') : offText ?? t('점검')}</Text>
    </View>
  );
}

export function Bar({ label, note, temp, pct, val, warn, open }: { label: string; note?: string; temp?: { text: string; hot: boolean } | null; pct: number; val: string; warn?: boolean; open?: boolean }) {
  const { c } = useTheme();
  const ty = useDashType();
  return (
    <View>
      <View style={ds.barLab}>
        <Text style={NUM(ty.body, c.muted, '600')}>{label}</Text>
        {note ? <Text style={NUM(ty.body, c.amberTx, '600')}>{note}</Text> : null}
        <Text style={NUM(ty.body, c.muted, '600')}>{temp ? <><Text style={{ color: temp.hot ? c.amberTx : c.muted }}>{temp.text}</Text>{' · '}</> : null}{val}{open != null ? `  ${open ? '▾' : '▸'}` : ''}</Text>
      </View>
      <View style={[ds.bar, { backgroundColor: c.elev }]}>
        <LinearGradient colors={warn ? [c.amber, c.amber] : [c.accent, c.accent2]}
          start={{ x: 0, y: 0 }} end={{ x: 1, y: 0 }} style={[ds.barFill, { width: `${pct}%` }]} />
      </View>
    </View>
  );
}

export function SubHead({ text, first }: { text: string; first?: boolean }) {
  const { c } = useTheme();
  const ty = useDashType();
  return (
    <Text style={{ color: c.muted, fontSize: ty.label, fontWeight: '700', letterSpacing: 0.6, marginTop: first ? 0 : 12, marginBottom: 4 }}>
      {text.toUpperCase()}
    </Text>
  );
}

export function TV({ k, v, tone }: { k: string; v?: string; tone?: 'green' | 'amber' | 'red' }) {
  const { c } = useTheme();
  const ty = useDashType();
  const col = tone === 'green' ? c.greenTx2 : tone === 'red' ? c.redTx : tone === 'amber' ? c.amber : c.text;
  return (
    <View style={ds.kv}>
      <Text style={{ color: c.muted, fontSize: ty.body, fontWeight: '500', marginRight: 10, flexShrink: 0 }}>{k}</Text>
      <Text style={{ color: col, fontSize: ty.body, fontWeight: '600', flexShrink: 1, textAlign: 'right' }}>{v || '—'}</Text>
    </View>
  );
}

export function Divider() {
  const { c } = useTheme();
  return <View style={{ height: 1, backgroundColor: c.line, opacity: 0.6, marginVertical: 8 }} />;
}

export const uptime = (s?: number) => {
  if (s == null) return '—';
  const d = Math.floor(s / 86400), h = Math.floor((s % 86400) / 3600), m = Math.floor((s % 3600) / 60);
  return d > 0 ? `${d}d ${h}h ${m}m` : `${h}h ${m}m`;
};
export const bootAt = (sec?: number) => {
  if (!sec) return '—';
  const d = new Date(sec * 1000), p = (x: number) => String(x).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
};

export const ds = StyleSheet.create({
  card: { borderWidth: 1, padding: 13, overflow: 'hidden' },
  cardFit: { flexGrow: 1, flexShrink: 0, flexBasis: 'auto' },
  rowFit: { flexDirection: 'row', flexWrap: 'wrap', alignItems: 'stretch', gap: 13, padding: 15, paddingBottom: 0 },
  cardWrapFit: { flexGrow: 1, flexShrink: 1, flexBasis: 340, minWidth: 0 },
  cardH: { flexDirection: 'row', alignItems: 'center', gap: 7, marginBottom: 8 },
  badge: { marginLeft: 'auto', paddingHorizontal: 7, paddingVertical: 2, borderRadius: 6 },
  kv: { flexDirection: 'row', justifyContent: 'space-between', alignItems: 'baseline', paddingVertical: 2 },
  sRow: { flexDirection: 'row', alignItems: 'center', gap: 8, paddingVertical: 2 },
  sDot: { width: 8, height: 8, borderRadius: 4 },
  barLab: { flexDirection: 'row', justifyContent: 'space-between', marginTop: 3 },
  bar: { height: 6, borderRadius: 3, marginVertical: 3, overflow: 'hidden' },
  barFill: { height: 6, borderRadius: 3 },
});

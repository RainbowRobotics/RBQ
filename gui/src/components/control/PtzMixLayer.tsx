import { useEffect, useState } from 'react';
import { StyleSheet, Text, View } from 'react-native';
import Svg, { Defs, LinearGradient, Line, Path, Polyline, Rect, Stop } from 'react-native-svg';
import { useThermalSettings } from '@/components/control/ThermalControls';
import { t } from '@/lib/i18n';
import {
  PALETTES, THERMAL_STALE_MS, TREND_MS, deg, faceLevel, thermalPictureRect, thermalTrend, usePtzFaces, useThermalView,
  type PtzFace, type ThermalView,
} from '@/lib/thermalView';

const W = 1280, H = 720;
const ZOOM_H = H * 2 / 3, TH_X = W * 2 / 3, TH_W = W - TH_X, TH_H = Math.min(ZOOM_H, TH_W * 3 / 4);
const LEVEL = [
  { name: '정상', color: '#34c759', text: '#5ad47d', bg: 'rgba(255,255,255,0.05)', line: 'rgba(255,255,255,0.14)' },
  { name: '주의', color: '#ff9f0a', text: '#ffb340', bg: 'rgba(255,159,10,0.10)', line: 'rgba(255,159,10,0.5)' },
  { name: '위험', color: '#ff453a', text: '#ff6b61', bg: 'rgba(255,69,58,0.12)', line: 'rgba(255,69,58,0.55)' },
];
const GREY = '#a8adb5', MAXC = '#ff8f86', MINC = '#8ccaff';

export function PtzMixLayer({ faceTemp }: { faceTemp: boolean }) {
  const view = useThermalView((v) => v.view);
  const at = useThermalView((v) => v.at);
  const faces = usePtzFaces((v) => v.faces);
  const facesAt = usePtzFaces((v) => v.at);
  const [box, setBox] = useState({ w: 0, h: 0 });
  const [, tick] = useState(0);
  useEffect(() => { const id = setInterval(() => tick((n) => n + 1), 1000); return () => clearInterval(id); }, []);
  const now = Date.now();
  const tv = view && now - at < THERMAL_STALE_MS ? view : null;
  const list = faceTemp && now - facesAt < THERMAL_STALE_MS ? faces : [];
  const k = box.w / W;
  return (
    <View pointerEvents="none" style={StyleSheet.absoluteFill} onLayout={(e) => setBox({ w: e.nativeEvent.layout.width, h: e.nativeEvent.layout.height })}>
      {k > 0 && (
        <View style={{ position: 'absolute', width: W, height: H, left: (box.w - W) / 2, top: (box.h - H) / 2, transform: [{ scale: k }] }}>
          <Svg width={W} height={H} style={StyleSheet.absoluteFill}>
            <Line x1={0} y1={ZOOM_H} x2={W} y2={ZOOM_H} stroke="rgba(255,255,255,0.12)" strokeWidth={1} />
            {tv && <Marks view={tv} />}
            {!faceTemp && <Trend now={now} />}
          </Svg>
          {tv && <Panel view={tv} />}
          {faceTemp ? <Faces list={list} /> : <TrendText now={now} />}
        </View>
      )}
    </View>
  );
}

function Marks({ view }: { view: ThermalView }) {
  const r = thermalPictureRect(TH_W, TH_H, view.width, view.height);
  const px = (x: number) => TH_X + r.x + ((x + 0.5) / view.width) * r.w, py = (y: number) => ZOOM_H - TH_H + r.y + ((y + 0.5) / view.height) * r.h;
  const cross = (x: number, y: number) => `M${px(x) - 9} ${py(y)}h18M${px(x)} ${py(y) - 9}v18`;
  return (
    <>
      <Path d={cross(view.max_point.x, view.max_point.y)} stroke="#ff3b30" strokeWidth={2.6} />
      <Path d={cross(view.min_point.x, view.min_point.y)} stroke="#3aa0ff" strokeWidth={2.6} />
    </>
  );
}

function Panel({ view }: { view: ThermalView }) {
  const s = useThermalSettings();
  const pal = PALETTES[view.palette] ?? PALETTES[0];
  const range = s.rangeMode === 1 ? `${t('범위')} ${t('고정')} ${s.lo}~${s.hi}°` : s.rangeMode === 0 ? `${t('범위')} ${t('자동')}` : '';
  return (
    <View style={styles.panel}>
      <View style={styles.row}>
        <Text style={styles.panelTitle}>{t('열화상 전체')}</Text>
        <Text style={styles.small}>{[t(pal.label), range].filter(Boolean).join(' · ')}</Text>
      </View>
      <View style={[styles.row, { justifyContent: 'flex-start', gap: 18 }]}>
        <Text style={styles.key}>{t('최고')} <Text style={[styles.big, { color: MAXC }]}>{deg(view.max)}</Text></Text>
        <Text style={styles.key}>{t('최저')} <Text style={[styles.big, { color: MINC }]}>{deg(view.min)}</Text></Text>
      </View>
      <View style={[styles.row, { gap: 8 }]}>
        <Text style={styles.tick}>{deg(view.lo)}</Text>
        <Svg width={200} height={8}>
          <Defs>
            <LinearGradient id="mixbar" x1="0" y1="0" x2="1" y2="0">
              {pal.stops.map(([o, c]) => <Stop key={o} offset={o} stopColor={c} />)}
            </LinearGradient>
          </Defs>
          <Rect x={0} y={0} width={200} height={8} rx={4} fill="url(#mixbar)" />
        </Svg>
        <Text style={styles.tick}>{deg(view.hi)}</Text>
      </View>
    </View>
  );
}

function Faces({ list }: { list: PtzFace[] }) {
  const n = [0, 0, 0];
  list.forEach((f) => { const l = faceLevel(f.t); if (l != null) n[l]++; });
  return (
    <>
      {list.map((f, i) => {
        const l = LEVEL[faceLevel(f.t) ?? 0];
        return (
          <View key={`tag${i}`} style={[styles.tag, { left: f.x * W, top: f.y * H - 34, borderColor: l.line }]}>
            <View style={[styles.dot, { backgroundColor: l.color }]} />
            <Text style={styles.tagText}>{deg(f.t)}</Text>
          </View>
        );
      })}
      <View style={styles.head}>
        <Text style={styles.headTitle}>{`${t('감지된 얼굴')} ${list.length}`}</Text>
        {[2, 1, 0].map((l) => (
          <View key={l} style={[styles.row, { gap: 5 }]}>
            <View style={[styles.dot, { backgroundColor: LEVEL[l].color }]} />
            <Text style={styles.count}>{`${t(LEVEL[l].name)} ${n[l]}`}</Text>
          </View>
        ))}
        <Text style={[styles.small, { marginLeft: 8 }]}>{`${t('기준')} ${t('주의')} 37.5° · ${t('위험')} 39.0°`}</Text>
      </View>
      {list.slice(0, 5).map((f, i) => {
        const l = LEVEL[faceLevel(f.t) ?? 0];
        return (
          <View key={`card${i}`} style={[styles.card, { left: 72 + 218 * i, backgroundColor: l.bg, borderColor: l.line }]}>
            <View style={{ width: 84 }} />
            <View>
              <Text style={styles.cardTemp}>{deg(f.t)}</Text>
              <Text style={[styles.count, { color: l.text, marginTop: 2 }]}>{f.t == null ? '—' : t(l.name)}</Text>
            </View>
          </View>
        );
      })}
    </>
  );
}

const CX0 = 120, CX1 = 1180, CY0 = 524, CY1 = 620;
function trendScale(now: number) {
  const pts = thermalTrend.filter((p) => now - p.t <= TREND_MS);
  if (!pts.length) return null;
  let lo = Math.min(...pts.map((p) => p.min)), hi = Math.max(...pts.map((p) => p.max));
  lo = Math.floor(lo - 2); hi = Math.ceil(hi + 2);
  if (hi - lo < 4) hi = lo + 4;
  const x = (tm: number) => CX1 - ((now - tm) / TREND_MS) * (CX1 - CX0), y = (v: number) => CY1 - ((v - lo) / (hi - lo)) * (CY1 - CY0);
  return { pts, lo, hi, x, y };
}

function Trend({ now }: { now: number }) {
  const s = trendScale(now);
  if (!s) return null;
  const line = (k: 'max' | 'min') => s.pts.map((p) => `${s.x(p.t).toFixed(1)},${s.y(p[k]).toFixed(1)}`).join(' ');
  return (
    <>
      <Path d={`M${CX0} ${CY0}H${CX1}M${CX0} ${(CY0 + CY1) / 2}H${CX1}M${CX0} ${CY1}H${CX1}`} stroke="rgba(255,255,255,0.1)" strokeWidth={1} />
      <Polyline points={line('max')} fill="none" stroke={MAXC} strokeWidth={2.4} />
      <Polyline points={line('min')} fill="none" stroke={MINC} strokeWidth={2.4} />
    </>
  );
}

function TrendText({ now }: { now: number }) {
  const s = trendScale(now);
  const last = s?.pts[s.pts.length - 1];
  return (
    <>
      <View style={styles.head}>
        <Text style={styles.headTitle}>{t('온도 추이')}</Text>
        <Text style={styles.small}>{t('열화상 전체 · 최근 3분')}</Text>
        <View style={[styles.row, { gap: 5 }]}><View style={[styles.legend, { backgroundColor: MAXC }]} /><Text style={styles.count}>{t('최고')}</Text></View>
        <View style={[styles.row, { gap: 5 }]}><View style={[styles.legend, { backgroundColor: MINC }]} /><Text style={styles.count}>{t('최저')}</Text></View>
      </View>
      {s && last ? (
        <>
          <Text style={[styles.tick, styles.abs, { left: 72, top: CY0 - 7 }]}>{`${s.hi}°`}</Text>
          <Text style={[styles.tick, styles.abs, { left: 72, top: (CY0 + CY1) / 2 - 7 }]}>{`${(s.lo + s.hi) / 2}°`}</Text>
          <Text style={[styles.tick, styles.abs, { left: 72, top: CY1 - 7 }]}>{`${s.lo}°`}</Text>
          <Text style={[styles.tick, styles.abs, { left: CX0, top: CY1 + 4 }]}>{t('3분 전')}</Text>
          <Text style={[styles.tick, styles.abs, { left: CX1 - 24, top: CY1 + 4 }]}>{t('지금')}</Text>
          <Text style={[styles.now, { top: s.y(last.max) - 10, color: MAXC }]}>{deg(last.max)}</Text>
          <Text style={[styles.now, { top: s.y(last.min) - 10, color: MINC }]}>{deg(last.min)}</Text>
        </>
      ) : null}
    </>
  );
}

const styles = StyleSheet.create({
  abs: { position: 'absolute' },
  row: { flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between' },
  panel: {
    position: 'absolute', left: 869, top: 62, width: 310, height: 92, gap: 5, paddingVertical: 9, paddingHorizontal: 14,
    backgroundColor: 'rgba(10,12,16,0.78)', borderWidth: 1, borderColor: 'rgba(255,255,255,0.16)', borderRadius: 14,
  },
  panelTitle: { color: '#fff', fontSize: 13, fontWeight: '800' },
  small: { color: GREY, fontSize: 11.5 },
  key: { color: GREY, fontSize: 12 },
  big: { fontSize: 19, fontWeight: '800' },
  tick: { color: '#d8dbe0', fontSize: 11 },
  tag: {
    position: 'absolute', flexDirection: 'row', alignItems: 'center', gap: 6, paddingVertical: 3, paddingHorizontal: 9,
    backgroundColor: 'rgba(10,12,16,0.78)', borderWidth: 1, borderRadius: 3,
  },
  tagText: { color: '#fff', fontSize: 15, fontWeight: '800' },
  dot: { width: 8, height: 8, borderRadius: 4 },
  legend: { width: 14, height: 3 },
  head: { position: 'absolute', left: 72, top: 492, width: 1136, flexDirection: 'row', alignItems: 'center', gap: 12 },
  headTitle: { color: '#fff', fontSize: 14, fontWeight: '800' },
  count: { color: '#fff', fontSize: 12.5, fontWeight: '700' },
  card: {
    position: 'absolute', top: 524, width: 206, height: 104, flexDirection: 'row', alignItems: 'center', gap: 10, padding: 8,
    borderWidth: 1, borderRadius: 14,
  },
  cardTemp: { color: '#fff', fontSize: 26, fontWeight: '800', lineHeight: 28 },
  now: { position: 'absolute', left: 1188, fontSize: 15, fontWeight: '800' },
});

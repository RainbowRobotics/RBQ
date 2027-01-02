import { Fragment, useEffect, useRef, useState } from 'react';
import { Platform, Pressable, StyleSheet, Text, View } from 'react-native';
import Svg, { Circle, Defs, Ellipse, Line, LinearGradient, Path, Rect, Stop, Text as SvgText } from 'react-native-svg';
import { create } from 'zustand';
import { Toggle } from '@/components/ui/controls';
import { notify } from '@/components/DoneToast';
import { t } from '@/lib/i18n';
import { rest } from '@/lib/rest';
import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import {
  GAINS, PALETTES, RANGE_STEP, THERMAL_STALE_MS, deg, stepRange, thermalPictureRect, useThermalView,
  type ThermalRegion, type ThermalView,
} from '@/lib/thermalView';

export type ThermalPopKind = 'tColor' | 'tRange' | 'tGain' | 'tRoi' | 'tMore';
export const isThermalPop = (p: string | null): p is ThermalPopKind => p === 'tColor' || p === 'tRange' || p === 'tGain' || p === 'tRoi' || p === 'tMore';
export type ThermalDraw = 'spot' | 'roi';
export const MAX_ROIS = 16;

type Settings = { palette: number | null; rangeMode: number | null; lo: number; hi: number; gain: number | null; ffc: boolean };
const NAMES = ['thermal_palette', 'thermal_range_mode', 'thermal_range_min', 'thermal_range_max', 'thermal_gain_mode', 'thermal_model'];
export const useThermalSettings = create<Settings>(() => ({ palette: null, rangeMode: null, lo: 20, hi: 40, gain: null, ffc: false }));
const ip = () => useRobot.getState().ip;
const num = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : null);

async function refresh() {
  try {
    const v = (await rest.ptzParamGet(ip(), NAMES)).values ?? {};
    useThermalSettings.setState({
      palette: num(v.thermal_palette), rangeMode: num(v.thermal_range_mode),
      lo: num(v.thermal_range_min) ?? 20, hi: num(v.thermal_range_max) ?? 40,
      gain: num(v.thermal_gain_mode), ffc: typeof v.thermal_model === 'string' && v.thermal_model !== '',
    });
  } catch { }
}

async function put(values: Record<string, number | string>, local: Partial<Settings> = {}) {
  useThermalSettings.setState(local);
  try {
    const bad = ((await rest.ptzParamSet(ip(), values)).results ?? []).find((r) => !r.ok);
    if (bad) { notify(`${t('열화상 설정 실패')}: ${bad.reason}`, 'warn'); void refresh(); }
  } catch {
    notify(t('열화상 설정 실패'), 'warn');
    void refresh();
  }
}

export function useThermalSettingsLoad(active: boolean) {
  useEffect(() => { if (active) void refresh(); }, [active]);
}

let sentRegions: { list: ThermalRegion[]; at: number } | null = null;
const regionsNow = (): ThermalRegion[] =>
  sentRegions && Date.now() - sentRegions.at < 1000 ? sentRegions.list : useThermalView.getState().view?.regions ?? [];
const setRegions = (list: ThermalRegion[]) => { sentRegions = { list, at: Date.now() }; void put({ thermal_roi: JSON.stringify(list) }); };
const clamp01 = (v: number) => Math.min(1, Math.max(0, v));

const layout = { w: 0, h: 0 };
export function addThermalRoi(kind: ThermalDraw, box: [number, number, number, number]) {
  const v = useThermalView.getState().view;
  if (!v || !layout.w || !layout.h) return;
  const r = thermalPictureRect(layout.w, layout.h, v.width, v.height);
  const u = (x: number) => clamp01((x * layout.w - r.x) / r.w), w = (y: number) => clamp01((y * layout.h - r.y) / r.h);
  const list = regionsNow();
  if (list.length >= MAX_ROIS) return;
  let id = 1;
  while (list.some((g) => g.id === id)) id++;
  const x1 = u(Math.min(box[0], box[2])), x2 = u(Math.max(box[0], box[2])), y1 = w(Math.min(box[1], box[3])), y2 = w(Math.max(box[1], box[3]));
  const round = (x: number) => Math.round(x * 1000) / 1000;
  const g: ThermalRegion = kind === 'spot'
    ? { id, type: 'spot', x: round(u(box[2])), y: round(w(box[3])) }
    : { id, type: 'rect', x: round(x1), y: round(y1), w: round(Math.max(0.01, x2 - x1)), h: round(Math.max(0.01, y2 - y1)) };
  if (g.type === 'rect' && (x2 - x1 <= 0 || y2 - y1 <= 0)) return;
  setRegions([...list, g]);
}

function Swatch({ palette, w = 18, h = 8 }: { palette: number; w?: number; h?: number }) {
  const p = PALETTES[palette] ?? PALETTES[0];
  const id = `tsw${palette}`;
  return (
    <Svg width={w} height={h}>
      <Defs>
        <LinearGradient id={id} x1="0" y1="0" x2="1" y2="0">
          {p.stops.map(([o, c]) => <Stop key={o} offset={o} stopColor={c} />)}
        </LinearGradient>
      </Defs>
      <Rect x={0} y={0} width={w} height={h} rx={2} fill={`url(#${id})`} />
    </Svg>
  );
}

function LabelBtn({ small, children, on, onPress, a11y }: { small?: string; children: React.ReactNode; on?: boolean; onPress: (cx: number | null) => void; a11y: string }) {
  const ref = useRef<View>(null);
  return (
    <Pressable ref={ref} accessibilityRole="button" accessibilityLabel={a11y} hitSlop={3}
      onPress={() => { const v = ref.current; if (!v) onPress(null); else v.measureInWindow((x, _y, w) => onPress(w > 0 ? x + w / 2 : null)); }}
      style={({ pressed }) => [styles.lb, on && styles.lbOn, pressed && !on && { backgroundColor: 'rgba(255,255,255,0.15)' }]}>
      {!!small && <Text style={[styles.lbSmall, on && { color: '#555' }]}>{small}</Text>}
      <View style={styles.inline}>{children}</View>
    </Pressable>
  );
}

export function ThermalButtons({ pop, onPop }: { pop: string | null; onPop: (p: ThermalPopKind | null, cx?: number | null) => void }) {
  const s = useThermalSettings();
  const nRoi = useThermalView((v) => v.view?.regions.length ?? 0);
  const tog = (k: ThermalPopKind) => (cx: number | null) => onPop(pop === k ? null : k, cx);
  const txt = (on: boolean) => [styles.lbVal, on && { color: '#111' }];
  const range = s.rangeMode == null ? '—' : s.rangeMode === 1 ? `${t('고정')} ${s.lo}~${s.hi}°` : t('자동');
  return (
    <>
      <LabelBtn small={t('색')} on={pop === 'tColor'} onPress={tog('tColor')} a11y={t('색')}>
        {s.palette != null && <Swatch palette={s.palette} />}
        <Text style={txt(pop === 'tColor')}>{s.palette == null ? '—' : t(PALETTES[s.palette]?.label ?? '—')}</Text>
      </LabelBtn>
      <LabelBtn small={t('범위')} on={pop === 'tRange'} onPress={tog('tRange')} a11y={t('온도 범위')}>
        <Text style={txt(pop === 'tRange')}>{range}</Text>
      </LabelBtn>
      {s.gain != null && (
        <LabelBtn small={t('게인')} on={pop === 'tGain'} onPress={tog('tGain')} a11y={t('게인')}>
          <Text style={txt(pop === 'tGain')}>{`${t(GAINS[s.gain]?.label ?? '—')} ${GAINS[s.gain]?.range ?? ''}`.trim()}</Text>
        </LabelBtn>
      )}
      <LabelBtn small="ROI" on={pop === 'tRoi'} onPress={tog('tRoi')} a11y="ROI">
        <Text style={txt(pop === 'tRoi')}>{t('{n}개').replace('{n}', String(nRoi))}</Text>
      </LabelBtn>
      <LabelBtn on={pop === 'tMore'} onPress={tog('tMore')} a11y={t('더보기')}>
        <Text style={txt(pop === 'tMore')}>⋯</Text>
      </LabelBtn>
    </>
  );
}

function Choice({ on, onPress, children, a11y, disabled }: { on?: boolean; onPress?: () => void; children: React.ReactNode; a11y: string; disabled?: boolean }) {
  return (
    <Pressable onPress={disabled ? undefined : onPress} accessibilityRole="button" accessibilityLabel={a11y} accessibilityState={{ selected: !!on }}
      style={({ pressed }) => [styles.ch, on && styles.chOn, pressed && { backgroundColor: 'rgba(255,255,255,0.12)' }, disabled && { opacity: 0.35 }]}>
      {children}
    </Pressable>
  );
}

function Step({ label, a11y, onStep, enabled }: { label: string; a11y: string; onStep: () => boolean; enabled: boolean }) {
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const stop = () => { if (timer.current) { clearTimeout(timer.current); timer.current = null; } };
  useEffect(() => stop, []);
  const go = (wait: number) => { timer.current = setTimeout(() => { if (onStep()) go(150); }, wait); };
  return (
    <Pressable accessibilityRole="button" accessibilityLabel={a11y} hitSlop={4} disabled={!enabled}
      onPressIn={() => { if (onStep()) go(400); }} onPressOut={stop} onLongPress={() => {}}
      style={({ pressed }) => [styles.step, { opacity: enabled ? 1 : 0.35 }, pressed && { backgroundColor: 'rgba(255,255,255,0.2)' }]}>
      <Text style={styles.stepTxt}>{label}</Text>
    </Pressable>
  );
}

export function ThermalPop({ kind, onDraw, onPresets }: {
  kind: ThermalPopKind; onDraw: (k: ThermalDraw) => void; onPresets: () => void;
}) {
  const s = useThermalSettings();
  const view = useThermalView((v) => v.view);
  const collapsed = useSettings((x) => x.panelCollapsed);
  const sendTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const send = () => {
    sendTimer.current = null;
    const v = useThermalSettings.getState();
    void put({ thermal_range_min: v.lo, thermal_range_max: v.hi });
  };
  useEffect(() => () => { if (sendTimer.current) { clearTimeout(sendTimer.current); send(); } }, []);
  const step = (which: 'lo' | 'hi', dir: 1 | -1) => {
    const cur = useThermalSettings.getState();
    const next = stepRange(cur.lo, cur.hi, which, dir);
    if (!next) return false;
    useThermalSettings.setState({ lo: next[0], hi: next[1] });
    if (sendTimer.current) clearTimeout(sendTimer.current);
    sendTimer.current = setTimeout(send, 500);
    return true;
  };
  const fixed = s.rangeMode === 1;

  if (kind === 'tColor') return (
    <View style={styles.col}>
      <Text style={styles.title}>{t('색')}</Text>
      {PALETTES.map((p, i) => (
        <Choice key={i} on={s.palette === i} a11y={t(p.label)} onPress={() => void put({ thermal_palette: i }, { palette: i })}>
          <Swatch palette={i} w={30} h={10} /><Text style={styles.chTxt}>{t(p.label)}</Text>
        </Choice>
      ))}
    </View>
  );
  if (kind === 'tRange') return (
    <View style={styles.col}>
      <Text style={styles.title}>{t('온도 범위')}</Text>
      <Choice on={s.rangeMode === 0} a11y={t('자동')} onPress={() => void put({ thermal_range_mode: 0 }, { rangeMode: 0 })}>
        <Text style={styles.chTxt}>{t('자동')}</Text>
      </Choice>
      <Choice on={fixed} a11y={t('고정')} onPress={() => void put({ thermal_range_mode: 1 }, { rangeMode: 1 })}>
        <Text style={[styles.chTxt, { marginRight: 6 }]}>{t('고정')}</Text>
        <Step label="−" a11y={t('최저 낮추기')} enabled={fixed} onStep={() => step('lo', -1)} />
        <Text style={styles.stepVal}>{`${s.lo}°`}</Text>
        <Step label="+" a11y={t('최저 올리기')} enabled={fixed && s.lo + RANGE_STEP < s.hi} onStep={() => step('lo', 1)} />
        <Text style={styles.chTxt}>~</Text>
        <Step label="−" a11y={t('최고 낮추기')} enabled={fixed && s.hi - RANGE_STEP > s.lo} onStep={() => step('hi', -1)} />
        <Text style={styles.stepVal}>{`${s.hi}°`}</Text>
        <Step label="+" a11y={t('최고 올리기')} enabled={fixed} onStep={() => step('hi', 1)} />
      </Choice>
    </View>
  );
  if (kind === 'tGain') return (
    <View style={styles.col}>
      <Text style={styles.title}>{t('게인')}</Text>
      {GAINS.map((g, i) => (
        <Choice key={i} on={s.gain === i} a11y={t(g.label)} onPress={() => void put({ thermal_gain_mode: i }, { gain: i })}>
          <Text style={[styles.chTxt, { minWidth: 30 }]}>{t(g.label)}</Text>
          {!!g.range && <Text style={styles.chSub}>{g.range.replace('°', ' °C')}</Text>}
        </Choice>
      ))}
      <Pressable accessibilityRole="button" style={styles.pill}
        onPress={async () => {
          try {
            const r = (await rest.ptzService(ip(), { thermal_store: true })).results?.[0];
            notify(r?.ok ? t('카메라에 저장했습니다') : `${t('저장 실패')}: ${r?.reason ?? ''}`, r?.ok ? 'ok' : 'warn');
          } catch { notify(t('저장 실패'), 'warn'); }
        }}>
        <Text style={styles.pillTxt}>{t('카메라에 저장')}</Text>
      </Pressable>
    </View>
  );
  if (kind === 'tRoi') {
    const regions = view?.regions ?? [];
    const val = (id: number) => view?.rois.find((r) => r.id === id);
    const full = regions.length >= MAX_ROIS;
    return (
      <View style={styles.col}>
        <Text style={styles.title}>{`ROI ${regions.length}/${MAX_ROIS}`}</Text>
        {regions.map((g) => {
          const v = val(g.id);
          const text = g.type === 'spot' ? deg(v?.avg) : `${t('최고')} ${deg(v?.max)} · ${t('평균')} ${deg(v?.avg)} · ${t('최저')} ${deg(v?.min)}`;
          return (
            <View key={g.id} style={styles.roiRow}>
              <Text style={[styles.chTxt, { width: 16 }]}>{g.id}</Text>
              <Text style={styles.chSub}>{g.type === 'spot' ? '•' : g.type === 'line' ? '╱' : g.type === 'ellipse' ? '⬭' : '▭'}</Text>
              <Text style={[styles.chSub, { flexShrink: 1 }]}>{text}</Text>
              <Pressable accessibilityRole="button" accessibilityLabel={t('삭제')} hitSlop={4} style={styles.x}
                onPress={() => setRegions(regionsNow().filter((r) => r.id !== g.id))}>
                <Text style={styles.pillTxt}>✕</Text>
              </Pressable>
            </View>
          );
        })}
        <View style={[styles.inline, { marginTop: 4 }]}>
          <Pressable accessibilityRole="button" disabled={full} style={[styles.pill, full && { opacity: 0.35 }]} onPress={() => onDraw('spot')}>
            <Text style={styles.pillTxt}>{t('+ 점')}</Text>
          </Pressable>
          <Pressable accessibilityRole="button" disabled={full} style={[styles.pill, full && { opacity: 0.35 }]} onPress={() => onDraw('roi')}>
            <Text style={styles.pillTxt}>{t('+ 네모')}</Text>
          </Pressable>
          {regions.length > 0 && (
            <Pressable accessibilityRole="button" style={styles.pill} onPress={() => setRegions([])}>
              <Text style={styles.pillTxt}>{t('전부 지우기')}</Text>
            </Pressable>
          )}
        </View>
      </View>
    );
  }
  const tg = (k: string, label: string) => (
    <View style={styles.tg}>
      <Text style={[styles.chTxt, { flex: 1 }]}>{t(label)}</Text>
      <Toggle value={!collapsed[k]} accessibilityLabel={t(label)} onChange={() => useSettings.getState().togglePanelCollapsed(k)} />
    </View>
  );
  return (
    <View style={styles.col}>
      <Text style={styles.title}>{t('표시')}</Text>
      {tg('thermalMarksOff', '최고·최저 자리')}
      {tg('thermalBarOff', '색 막대·최고/최저 숫자')}
      {tg('thermalRoiOff', 'ROI 값')}
      <View style={[styles.inline, { marginTop: 6, flexWrap: 'wrap' }]}>
        {s.ffc && (
          <Pressable accessibilityRole="button" style={styles.pill}
            onPress={async () => {
              try { const r = (await rest.ptzService(ip(), { thermal_ffc: true })).results?.[0]; if (!r?.ok) notify(`${t('FFC 보정 실패')}: ${r?.reason ?? ''}`, 'warn'); }
              catch { notify(t('FFC 보정 실패'), 'warn'); }
            }}>
            <Text style={styles.pillTxt}>{t('FFC 보정')}</Text>
          </Pressable>
        )}
        <Pressable accessibilityRole="button" style={styles.pill} onPress={onPresets}><Text style={styles.pillTxt}>{`★ ${t('위치 프리셋')}`}</Text></Pressable>
      </View>
    </View>
  );
}

const MARK = 7;
const FONT = Platform.OS === 'web' ? 'system-ui, sans-serif' : undefined;
function label(x: number, y: number, text: string, color: string, anchor: 'start' | 'middle' | 'end' = 'start') {
  return (
    <>
      <SvgText x={x} y={y} fill="none" stroke="rgba(0,0,0,0.8)" strokeWidth={3} strokeLinejoin="round" fontSize={12} fontWeight="bold" fontFamily={FONT} textAnchor={anchor}>{text}</SvgText>
      <SvgText x={x} y={y} fill={color} fontSize={12} fontWeight="bold" fontFamily={FONT} textAnchor={anchor}>{text}</SvgText>
    </>
  );
}

export function ThermalLayer({ cover }: { cover: number }) {
  const view = useThermalView((v) => v.view);
  const at = useThermalView((v) => v.at);
  const rangeMode = useThermalSettings((s) => s.rangeMode);
  const collapsed = useSettings((x) => x.panelCollapsed);
  const [size, setSize] = useState({ w: 0, h: 0 });
  const [, tick] = useState(0);
  useEffect(() => { const id = setInterval(() => tick((n) => n + 1), 1000); return () => clearInterval(id); }, []);
  const fresh = !!view && Date.now() - at < THERMAL_STALE_MS;
  return (
    <View pointerEvents="none" style={StyleSheet.absoluteFill}
      onLayout={(e) => { const { width, height } = e.nativeEvent.layout; layout.w = width; layout.h = height; setSize({ w: width, h: height }); }}>
      {fresh && size.w > 0 && <ThermalMarks view={view} w={size.w} h={size.h} cover={cover} fixed={rangeMode === 1}
        marks={!collapsed.thermalMarksOff} bar={!collapsed.thermalBarOff} rois={!collapsed.thermalRoiOff} />}
    </View>
  );
}

function ThermalMarks({ view, w, h, cover, fixed, marks, bar, rois }: { view: ThermalView; w: number; h: number; cover: number; fixed: boolean; marks: boolean; bar: boolean; rois: boolean }) {
  const r = thermalPictureRect(w, h, view.width, view.height);
  const px = (x: number) => r.x + ((x + 0.5) / view.width) * r.w, py = (y: number) => r.y + ((y + 0.5) / view.height) * r.h;
  const nx = (x: number) => r.x + x * r.w, ny = (y: number) => r.y + y * r.h;
  const val = (id: number) => view.rois.find((v) => v.id === id);
  const pal = PALETTES[view.palette] ?? PALETTES[0];
  const PW = 66, right = Math.min(r.x + r.w, w - cover), barX = right - 14;
  const top = Math.max(r.y + 8, 64);
  const barTop = top + 76, barBot = Math.max(barTop + 40, Math.min(r.y + r.h - 70, top + 76 + r.h * 0.32));
  return (
    <Svg width={w} height={h} style={StyleSheet.absoluteFill}>
      <Defs>
        <LinearGradient id="tbar" x1="0" y1="1" x2="0" y2="0">
          {pal.stops.map(([o, col]) => <Stop key={o} offset={o} stopColor={col} />)}
        </LinearGradient>
      </Defs>
      {rois && view.regions.map((g) => {
        const v = val(g.id);
        if (g.type === 'spot') return (
          <Fragment key={g.id}>
            <Circle cx={nx(g.x ?? 0)} cy={ny(g.y ?? 0)} r={5} stroke="#fff" strokeWidth={1.5} fill="none" />
            {label(nx(g.x ?? 0) - 8, ny(g.y ?? 0) - 8, `${g.id} · ${deg(v?.avg)}`, '#fff', 'end')}
          </Fragment>
        );
        if (g.type === 'line') return (
          <Fragment key={g.id}>
            <Line x1={nx(g.x1 ?? 0)} y1={ny(g.y1 ?? 0)} x2={nx(g.x2 ?? 0)} y2={ny(g.y2 ?? 0)} stroke="#fff" strokeWidth={1.5} />
            {label(nx(g.x1 ?? 0), ny(g.y1 ?? 0) - 6, `${g.id} · ${deg(v?.max)}`, '#fff')}
          </Fragment>
        );
        const x = nx(g.x ?? 0), y = ny(g.y ?? 0), gw = (g.w ?? 0) * r.w, gh = (g.h ?? 0) * r.h;
        return (
          <Fragment key={g.id}>
            {g.type === 'ellipse'
              ? <Ellipse cx={x + gw / 2} cy={y + gh / 2} rx={gw / 2} ry={gh / 2} stroke="#fff" strokeWidth={1.5} fill="none" />
              : <Rect x={x} y={y} width={gw} height={gh} stroke="#fff" strokeWidth={1.5} fill="none" />}
            {label(x + 2, y - 5, `${g.id} · ${deg(v?.max)}`, '#fff')}
          </Fragment>
        );
      })}
      {marks && (
        <>
          <Path d={`M${px(view.max_point.x) - MARK} ${py(view.max_point.y)}h${2 * MARK}M${px(view.max_point.x)} ${py(view.max_point.y) - MARK}v${2 * MARK}`} stroke="#ff3b30" strokeWidth={2.2} />
          {label(px(view.max_point.x) - 9, py(view.max_point.y) + 17, t('최고'), '#ffc2bd', 'end')}
          <Path d={`M${px(view.min_point.x) - MARK} ${py(view.min_point.y)}h${2 * MARK}M${px(view.min_point.x)} ${py(view.min_point.y) - MARK}v${2 * MARK}`} stroke="#3aa0ff" strokeWidth={2.2} />
          {label(px(view.min_point.x) + 9, py(view.min_point.y) + 17, t('최저'), '#bfe0ff')}
        </>
      )}
      {bar && (
        <>
          <Rect x={right - PW - 6} y={top} width={PW} height={barBot - top + 22} rx={8} fill="rgba(0,0,0,0.45)" />
          {label(right - 6 - PW / 2, top + 14, t('전체 최고'), '#cfcfcf', 'middle')}
          {label(right - 6 - PW / 2, top + 30, deg(view.max), '#ff8f86', 'middle')}
          {label(right - 6 - PW / 2, top + 48, t('전체 최저'), '#cfcfcf', 'middle')}
          {label(right - 6 - PW / 2, top + 64, deg(view.min), '#8ccaff', 'middle')}
          <Rect x={barX - 4} y={barTop} width={8} height={barBot - barTop} rx={2} fill="url(#tbar)" stroke="rgba(255,255,255,0.4)" strokeWidth={1} />
          {label(barX - 8, barTop + 5, deg(view.hi), '#fff', 'end')}
          {label(barX - 8, barBot + 4, deg(view.lo), '#fff', 'end')}
          {fixed && label(barX - 8, (barTop + barBot) / 2 + 4, t('고정'), '#bbb', 'end')}
        </>
      )}
    </Svg>
  );
}

const styles = StyleSheet.create({
  inline: { flexDirection: 'row', alignItems: 'center', gap: 6 },
  lb: { minWidth: 56, height: 40, borderRadius: 10, borderWidth: 1, borderColor: 'rgba(255,255,255,0.22)', paddingHorizontal: 9, justifyContent: 'center' },
  lbOn: { backgroundColor: '#fff', borderColor: '#fff' },
  lbSmall: { color: 'rgba(255,255,255,0.65)', fontSize: 10, lineHeight: 12 },
  lbVal: { color: '#fff', fontSize: 12.5, fontWeight: '800', lineHeight: 16 },
  col: { gap: 5 },
  title: { color: '#fff', fontSize: 12.5, fontWeight: '800', marginBottom: 2 },
  ch: { flexDirection: 'row', alignItems: 'center', gap: 8, paddingHorizontal: 8, paddingVertical: 5, borderRadius: 9, borderWidth: 1, borderColor: 'rgba(255,255,255,0.18)' },
  chOn: { borderColor: '#fff', backgroundColor: 'rgba(255,255,255,0.12)' },
  chTxt: { color: '#fff', fontSize: 12, fontWeight: '800' },
  chSub: { color: 'rgba(255,255,255,0.75)', fontSize: 11.5 },
  step: { width: 26, height: 26, borderRadius: 13, borderWidth: 1, borderColor: 'rgba(255,255,255,0.35)', alignItems: 'center', justifyContent: 'center' },
  stepTxt: { color: '#fff', fontSize: 14, fontWeight: '800', lineHeight: 16 },
  stepVal: { color: '#fff', fontSize: 12, fontWeight: '800', minWidth: 30, textAlign: 'center' },
  pill: { height: 28, borderRadius: 14, borderWidth: 1, borderColor: 'rgba(255,255,255,0.3)', paddingHorizontal: 10, justifyContent: 'center', alignSelf: 'flex-start' },
  pillTxt: { color: '#fff', fontSize: 11.5, fontWeight: '700' },
  roiRow: { flexDirection: 'row', alignItems: 'center', gap: 8, paddingVertical: 3, borderBottomWidth: 1, borderBottomColor: 'rgba(255,255,255,0.1)' },
  x: { width: 26, height: 24, borderRadius: 12, borderWidth: 1, borderColor: 'rgba(255,255,255,0.3)', alignItems: 'center', justifyContent: 'center', marginLeft: 'auto' },
  tg: { flexDirection: 'row', alignItems: 'center', gap: 10, paddingVertical: 2, minWidth: 190 },
});

import { useEffect, useRef, useState } from 'react';
import { View, Text, StyleSheet, useWindowDimensions } from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { useRouter } from 'expo-router';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { Tappable } from '@/components/anim';
import { Popover } from '@/components/ui/overlays';
import { Toggle, Slider, Segmented } from '@/components/ui/controls';
import { railAnchor } from '@/components/control/ToolRail';
import { putErrorText, oldIfText } from '@/components/panels/LedBottomGroup';
import { useRobot } from '@/store/robot';
import { useLedBottom } from '@/store/ledBottom';
import { actions } from '@/lib/rest';
import { useLedBottomPoll } from '@/lib/useLedBottomPoll';
import { t } from '@/lib/i18n';
import {
  lightSetting, lightChoiceOf, lightPct, ledPutBody, ledUsable, ledNow, ledOldIfFw, ledReportedAt, verifyLed,
  lightPresetPuts, lightPresetOf, lightPresetNow, LIGHT_PRESETS,
  LIGHT_COLORS, LIGHT_DEFAULT, LED_OFF, LED_SIDES, LED_VERIFY_MS,
  type LightChoice, type LightColor, type LightSpeed, type LedSetting, type LedSide, type LedTarget,
  type LedPut, type LightPreset, type LightPresetKey,
} from '@/lib/ledBottom';

const COLOR_NAME: Record<LightColor, string> = { white: '흰색', red: '빨강', green: '초록', blue: '파랑' };
const COLOR_SWATCH: Record<LightColor, string> = { white: '#f4f4f4', red: '#ff453a', green: '#32d74b', blue: '#0a84ff' };
const PRESET_SWATCH: Record<LightPresetKey, [string, string]> = {
  police: [COLOR_SWATCH.red, COLOR_SWATCH.blue], warning: ['#f2a01d', '#f2a01d'], work: [COLOR_SWATCH.white, COLOR_SWATCH.white],
  calm: ['#8fb4f0', '#8fb4f0'], nav: [COLOR_SWATCH.red, COLOR_SWATCH.green],
};
const SPEED_NAME: Record<LightSpeed, string> = { slow: '느리게', normal: '보통', fast: '빠르게' };
const TARGETS: { key: LedTarget; label: string }[] = [{ key: 'both', label: '양쪽' }, { key: 'left', label: '왼쪽' }, { key: 'right', label: '오른쪽' }];
const sidesOf = (tg: LedTarget): LedSide[] => (tg === 'both' ? LED_SIDES : [tg]);

function choiceText(s: LedSetting): string {
  if (s.mode === 'off') return t('꺼짐');
  const c = lightChoiceOf(s);
  if (!c) return t('직접 설정한 색');
  return `${t(COLOR_NAME[c.color])} ${c.pct}%${c.blink ? ` · ${t('깜빡임')} ${t(SPEED_NAME[c.speed])}` : ''}`;
}

export function LightPopover({ onClose }: { onClose: () => void }) {
  const { height: winH } = useWindowDimensions();
  const insets = useSafeAreaInsets();
  const pos = { ...railAnchor(winH, 'right', insets.right), width: 280 };
  const { c } = useTheme();
  const router = useRouter();
  const ip = useRobot((s) => s.ip);
  const remember = useLedBottom((s) => s.remember);
  const setLastLit = useLedBottom((s) => s.setLastLit);
  const { read, unsupported } = useLedBottomPoll(true);
  const [target, setTarget] = useState<LedTarget>('both');
  const [choice, setChoice] = useState<LightChoice>(() => useLedBottom.getState().lastLit ?? LIGHT_DEFAULT);
  const [on, setOn] = useState(false);
  const [pct, setPct] = useState(choice.pct);
  const [err, setErr] = useState<string | null>(null);
  const [sent, setSent] = useState<{ want: Partial<Record<LedSide, LedSetting>>; preset?: LightPresetKey; at: number } | null>(null);
  const seq = useRef(0);
  const opened = useRef(false);
  const now = Date.now();
  const usable = ledUsable(read, now) ? read : null;

  useEffect(() => {
    if (opened.current || !usable) return;
    opened.current = true;
    const lit = LED_SIDES.map((sd) => usable.st[sd]).find((s) => s.mode !== 'off');
    setOn(!!lit);
    const ch = lit ? lightChoiceOf(lit) : null;
    if (ch) { setChoice(ch); setPct(ch.pct); setLastLit(ch); }
  }, [usable, setLastLit]);

  const put = async (puts: LedPut[]): Promise<boolean> => {
    const my = ++seq.current;
    const t0 = Date.now();
    const want: Partial<Record<LedSide, LedSetting>> = {};
    let failed = false;
    setErr(null);
    const jobs: Promise<void>[] = [];
    for (const { side, s, afterMs } of puts) {
      const wait = t0 + afterMs - Date.now();
      if (wait > 0) await new Promise((r) => setTimeout(r, wait));
      if (failed || my !== seq.current) break;
      jobs.push(actions.ledBottomSet(ip, ledPutBody(side, s)).then(() => {
        for (const sd of sidesOf(side)) { want[sd] = s; remember(sd, s, 'sent', Date.now()); }
      }, (e) => { failed = true; setErr(putErrorText(e)); }));
    }
    await Promise.all(jobs);
    if (failed || my !== seq.current) return false;
    setSent({ want, at: Date.now() });
    return true;
  };
  const send = async (nextOn: boolean, next: LightChoice, tg: LedTarget) => {
    if (await put([{ side: tg, s: nextOn ? lightSetting(next) : LED_OFF, afterMs: 0 }]) && nextOn) setLastLit(next);
  };
  const putPreset = async (p: LightPreset): Promise<boolean> => {
    const my = ++seq.current;
    setErr(null);
    try { await actions.ledBottomSet(ip, { preset: p.key }); } catch (e) {
      if (my === seq.current) setErr(putErrorText(e));
      return false;
    }
    if (my !== seq.current) return false;
    const at = Date.now();
    remember('right', p.right, 'sent', at);
    remember('left', p.left, 'sent', at + (p.gapMs ?? 0));
    setSent({ want: { right: p.right, left: p.left }, preset: p.key, at });
    return true;
  };
  const pickPreset = async (p: LightPreset) => {
    setOn(true); setTarget('both');
    if (p.choice) { setChoice(p.choice); setPct(p.choice.pct); }
    if (await (read?.st.presets.includes(p.key) ? putPreset(p) : put(lightPresetPuts(p))) && p.choice) setLastLit(p.choice);
  };
  const pick = (patch: Partial<LightChoice>) => {
    const next = { ...choice, ...patch };
    setChoice(next); setOn(true);
    void send(true, next, target);
  };

  const late = sent && usable && ledReportedAt(usable) >= sent.at && now - sent.at >= LED_VERIFY_MS
    && (sent.preset ? usable.st.preset !== sent.preset : LED_SIDES.some((sd) => sent.want[sd] && verifyLed(sent.want[sd], usable.st[sd]) === 'differs'));

  const cur = ledNow(read, now);
  const known = lightPresetNow(read, now);
  const preset = sent && now - sent.at < LED_VERIFY_MS ? lightPresetOf(sent.want) : known;
  const presetOnly = !!preset && !preset.choice;
  const blinks = on && presetOnly ? preset.right.mode === 'blink' : choice.blink;
  const oldIf = ledOldIfFw(read, now);
  let status: string;
  if (unsupported) status = t('로봇 소프트웨어에 이 기능이 없습니다. 업데이트가 필요합니다');
  else if (read === undefined) status = t('읽는 중…');
  else if (cur) {
    const [r, l] = [choiceText(cur.right), choiceText(cur.left)];
    status = known && !known.choice ? t(known.label) : r === l ? r : `${t('왼쪽')} ${l} · ${t('오른쪽')} ${r}`;
  } else if (oldIf !== null) status = oldIfText(oldIf);
  else status = t('로봇에서 읽지 못했어요');
  const off = unsupported;
  const label = (s: string) => <Text style={[styles.lbl, { color: c.dim }]}>{s}</Text>;

  return (
    <Popover onClose={onClose} style={pos}>
      <View style={styles.head}>
        <Icon name="bulb" size={13} color={c.accent2} />
        <Text style={{ color: c.muted, fontSize: 11, fontWeight: '600' }}>
          {t('하단 라이트')} <Text style={{ color: c.dim, fontWeight: '500' }}>{t('· 배 밑 LED 2개')}</Text>
        </Text>
      </View>

      <View style={[styles.power, { backgroundColor: c.elev, borderColor: c.line }]}>
        <View style={{ flex: 1 }}>
          <Text style={{ color: c.text, fontSize: 14, fontWeight: '700' }}>{on ? t('켜짐') : t('꺼짐')}</Text>
          <Text style={{ color: c.dim, fontSize: 11, marginTop: 2 }}>{t('로봇')}: {status}</Text>
        </View>
        <Toggle value={on} disabled={off} accessibilityLabel={t('하단 라이트')}
          onChange={(v) => { setOn(v); void send(v, choice, v ? target : 'both'); }} />
      </View>

      {label(t('프리셋'))}
      <View style={styles.colors}>
        {LIGHT_PRESETS.map((p) => {
          const sel = on && preset?.key === p.key;
          return (
            <Tappable key={p.key} disabled={off} onPress={() => { void pickPreset(p); }} accessibilityLabel={`${t('프리셋')} ${t(p.label)}`}
              style={[styles.swatchWrap, styles.presetWrap, { borderColor: sel ? c.accent2 : 'transparent' }]}>
              <View style={[styles.swatch, styles.split, { borderColor: c.line2 }]}>
                {PRESET_SWATCH[p.key].map((bg, i) => <View key={i} style={{ flex: 1, backgroundColor: bg }} />)}
              </View>
              <Text numberOfLines={1} style={{ color: sel ? c.text : c.dim, fontSize: 10, marginTop: 3 }}>{t(p.label)}</Text>
            </Tappable>
          );
        })}
      </View>

      {label(t('색'))}
      <View style={styles.colors}>
        {LIGHT_COLORS.map((k) => {
          const sel = choice.color === k && !(on && presetOnly);
          return (
            <Tappable key={k} disabled={off} onPress={() => pick({ color: k })} accessibilityLabel={t(COLOR_NAME[k])}
              style={[styles.swatchWrap, { borderColor: sel ? (on ? c.accent2 : c.line2) : 'transparent' }]}>
              <View style={[styles.swatch, { backgroundColor: COLOR_SWATCH[k], borderColor: c.line2 }]} />
              <Text style={{ color: sel ? c.text : c.dim, fontSize: 10, marginTop: 3 }}>{t(COLOR_NAME[k])}</Text>
            </Tappable>
          );
        })}
      </View>

      {label(`${t('밝기')} ${pct}%`)}
      <View pointerEvents={off ? 'none' : 'auto'} style={off ? { opacity: 0.4 } : undefined}>
        <Slider value={pct} width="100%" onChange={(v) => setPct(lightPct(v))} onCommit={(v) => { setPct(lightPct(v)); pick({ pct: lightPct(v) }); }} />
      </View>

      {label(t('켜는 방식'))}
      <Segmented value={blinks ? 'blink' : 'on'} disabled={off}
        options={[{ key: 'on', label: t('켜 두기') }, { key: 'blink', label: t('깜빡이기') }]}
        onChange={(v) => pick({ blink: v === 'blink' })} />
      {blinks && (
        <View style={{ marginTop: 6 }}>
          <Segmented value={on && presetOnly ? ('' as LightSpeed) : choice.speed} disabled={off}
            options={(Object.keys(SPEED_NAME) as LightSpeed[]).map((k) => ({ key: k, label: t(SPEED_NAME[k]) }))}
            onChange={(v) => pick({ blink: true, speed: v })} />
        </View>
      )}

      {label(t('어느 쪽'))}
      <Segmented value={target} disabled={off} options={TARGETS.map((o) => ({ key: o.key, label: t(o.label) }))}
        onChange={(v) => { setTarget(v); if (on && !presetOnly) void send(true, choice, v); }} />

      {(err || late) && (
        <Text style={{ color: c.redbright, fontSize: 11, marginTop: 10 }}>{err ?? t('로봇 값이 보낸 값과 달라요 — 잠시 뒤 다시 확인해 주세요')}</Text>
      )}
      <Tappable onPress={() => { onClose(); router.push('/maintenance?sec=pwr'); }} style={{ marginTop: 12 }}>
        <Text style={{ color: c.dim, fontSize: 11 }}>{t('좌우 다른 색·R·G·B 직접 넣기는 정비 › 전원')} ›</Text>
      </Tappable>
    </Popover>
  );
}

const styles = StyleSheet.create({
  head: { flexDirection: 'row', alignItems: 'center', gap: 6, marginBottom: 10 },
  power: { flexDirection: 'row', alignItems: 'center', gap: 10, padding: 10, borderRadius: 10, borderWidth: 1 },
  lbl: { fontSize: 11, fontWeight: '700', marginTop: 12, marginBottom: 6 },
  colors: { flexDirection: 'row', justifyContent: 'space-between' },
  swatchWrap: { alignItems: 'center', paddingVertical: 4, paddingHorizontal: 6, borderRadius: 10, borderWidth: 2 },
  presetWrap: { flex: 1, paddingHorizontal: 0 },
  split: { flexDirection: 'row', overflow: 'hidden' },
  swatch: { width: 30, height: 30, borderRadius: 15, borderWidth: 1 },
});

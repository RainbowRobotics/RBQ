import { describe, expect, it } from 'vitest';
import { LIGHT_BLINK_MS, LIGHT_PRESETS, LED_OFF, ledInputError, ledTrackNext, lightPresetNow, lightPresetOf, lightPresetPuts, lightSetting, normalizeLedBottom, type LightPreset } from './ledBottom';

const get = (k: string) => LIGHT_PRESETS.find((p) => p.key === k) as LightPreset;

const wire = (p: Pick<LightPreset, 'right' | 'left'>, more: object = {}, now = 1000) => {
  const side = (x: LightPreset['right']) => ({ ...x, actual: x.rgb, limited: false, lpf_w: 1, legacy: false });
  const st = normalizeLedBottom({ led_bottom: { age_ms: 0, configured: true, if_fw: 0, right: side(p.right), left: side(p.left), ...more } });
  if (!st) throw new Error('normalize');
  return { st, receivedAt: now };
};

describe('지금 켜진 프리셋', () => {
  it('옛 로봇(칸 없음) — 이름으로 켤 수 없고, 양쪽 설정으로 알아본다', () => {
    const r = wire(get('police'));
    expect(r.st.presets).toEqual([]);
    expect(r.st.preset).toBeNull();
    expect(lightPresetNow(r, 1000)?.key).toBe('police');
  });
  it('새 로봇 — 로봇이 알려 준 이름이 이긴다', () => {
    const presets = LIGHT_PRESETS.map((p) => p.key);
    expect(wire(get('nav'), { presets, preset: 'nav' }).st.presets).toEqual(presets);
    expect(lightPresetNow(wire(get('nav'), { presets, preset: 'nav' }), 1000)?.key).toBe('nav');
    expect(lightPresetNow(wire(get('police'), { presets, preset: '' }), 1000)).toBeNull();
    expect(lightPresetNow(wire(get('police'), { presets, preset: 'later' }), 1000)).toBeNull();
  });
  it('3초 넘은 값은 쓰지 않는다', () => { expect(lightPresetNow(wire(get('work')), 5000)).toBeNull(); });
});

describe('라이트 프리셋', () => {
  it('모두 로봇이 받는 범위이고, 보낸 그대로 읽히면 그 프리셋으로 알아본다', () => {
    for (const p of LIGHT_PRESETS) {
      expect(ledInputError(p.right), p.key).toBeNull();
      expect(ledInputError(p.left), p.key).toBeNull();
      expect(lightPresetOf(p)?.key).toBe(p.key);
    }
  });
  it('경찰 — 왼쪽을 반 주기 늦게 한 번 보낸다(왼쪽 빨강 · 오른쪽 파랑)', () => {
    const p = get('police');
    expect(lightPresetPuts(p).map((x) => [x.side, x.s.rgb, x.afterMs])).toEqual([['right', [0, 0, 255], 0], ['left', [255, 0, 0], 250]]);
    expect(p.left.on_ms).toBe(p.gapMs);
    expect(p.left.off_ms).toBe(p.gapMs);
  });
  it('경찰 — 어떤 빠르기로 깜빡이던 중에도 시계가 새로 시작한다(시간이 겹치면 교대가 안 된다)', () => {
    for (const speed of Object.keys(LIGHT_BLINK_MS) as (keyof typeof LIGHT_BLINK_MS)[]) {
      const was = lightSetting({ color: 'red', pct: 100, blink: true, speed });
      expect(ledTrackNext({ s: was, since: 1 }, get('police').left, 500, null).since).toBe(500);
    }
    expect(get('warning').left.on_ms).not.toBe(get('police').left.on_ms);
  });
  it('좌우가 같으면 명령 하나, 다르면 띄워서 둘', () => {
    expect(lightPresetPuts(get('work'))).toEqual([{ side: 'both', s: get('work').right, afterMs: 0 }]);
    expect(lightPresetPuts(get('nav')).map((x) => x.afterMs)).toEqual([0, 100]);
  });
  it('좌우가 뒤바뀌었거나 한쪽만 알거나 꺼져 있으면 프리셋이 아니다', () => {
    const p = get('police');
    expect(lightPresetOf({ right: p.left, left: p.right })).toBeNull();
    expect(lightPresetOf({ right: p.right })).toBeNull();
    expect(lightPresetOf({ right: LED_OFF, left: LED_OFF })).toBeNull();
    expect(lightPresetOf(null)).toBeNull();
  });
});

import { describe, it, expect } from 'vitest';
import {
  normalizeLedBottom, ledStale, ledUsable, ledField, ledInputError, ledPutBody, sameLed, verifyLed, judgeApply, roundBlinkMs,
  ledChoiceOf, ledOldIfFw, ledNow, ledTrackNext, ledShownAt, ledDisplay, LED_OFF, LED_MIN_IF_FW, LED_PRESETS, type LedSetting, type LedReport, type LedRead,
  lightSetting, lightChoiceOf, lightPct, LIGHT_COLORS, LIGHT_MAX, type LightChoice, type LightSpeed,
} from './ledBottom';

const RESP = {
  led_bottom: {
    age_ms: 420,
    configured: true,
    right: { mode: 'blink', rgb: [0, 255, 0], on_ms: 800, off_ms: 800, count: 0, actual: [0, 255, 0], limited: false, lpf_w: 10.0, legacy: false },
    left: { mode: 'on', rgb: [0, 127, 0], on_ms: 0, off_ms: 0, count: 0, actual: [0, 127, 0], limited: false, lpf_w: 10.0, legacy: false },
    if_fw: 261006,
  },
};

const set = (p: Partial<LedSetting>): LedSetting => ({ mode: 'on', rgb: [0, 127, 0], on_ms: 0, off_ms: 0, count: 0, ...p });
const rep = (p: Partial<LedReport>): LedReport => ({ ...set({}), actual: [0, 0, 0], limited: false, lpf_w: 0, legacy: false, ...p });

describe('normalizeLedBottom', () => {
  it('계약 예시를 그대로 읽는다', () => {
    const st = normalizeLedBottom(RESP)!;
    expect(st.ageMs).toBe(420);
    expect(st.configured).toBe(true);
    expect(st.right).toMatchObject({ mode: 'blink', rgb: [0, 255, 0], on_ms: 800, off_ms: 800, count: 0, lpf_w: 10 });
    expect(st.left).toMatchObject({ mode: 'on', actual: [0, 127, 0], limited: false, legacy: false });
    expect(st.ifFw).toBe(261006);
  });
  it('if_fw 가 없거나(그 전 로봇 소프트웨어) 정수가 아니면 0(모름)', () => {
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, if_fw: undefined } })!.ifFw).toBe(0);
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, if_fw: '261003' } })!.ifFw).toBe(0);
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, if_fw: 2.5 } })!.ifFw).toBe(0);
  });
  it('모양이 다르면 null — 시뮬의 {result:"ok"}·한쪽 누락·모르는 동작·rgb 범위 밖', () => {
    expect(normalizeLedBottom({ result: 'ok' })).toBeNull();
    expect(normalizeLedBottom(undefined)).toBeNull();
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, left: undefined } })).toBeNull();
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, right: { ...RESP.led_bottom.right, mode: 'flash' } } })).toBeNull();
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, right: { ...RESP.led_bottom.right, rgb: [0, 256, 0] } } })).toBeNull();
    expect(normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, age_ms: undefined } })).toBeNull();
  });
  it('깜빡이기가 아니면 시간·횟수는 0 으로 읽는다', () => {
    const st = normalizeLedBottom({ led_bottom: { ...RESP.led_bottom, left: { ...RESP.led_bottom.left, on_ms: 5, count: 3 } } })!;
    expect(st.left).toMatchObject({ on_ms: 0, off_ms: 0, count: 0 });
  });
});

describe('ledStale — 읽지 못함', () => {
  const st = normalizeLedBottom(RESP)!;
  const at = (ageMs: number, receivedAt = 10_000): LedRead => ({ st: { ...st, ageMs }, receivedAt });
  it('응답 없음 · 한 번도 못 받음(-1) · IF 가 알려 준 지 3초 넘음', () => {
    expect(ledStale(null, 10_000)).toBe(true);
    expect(ledStale(at(-1), 10_000)).toBe(true);
    expect(ledStale(at(3001), 10_000)).toBe(true);
    expect(ledStale(at(3000), 10_000)).toBe(false);
    expect(ledStale(at(420), 10_000)).toBe(false);
  });
  it('GET 이 답하지 않는 동안에도 나이를 지금 기준으로 다시 잰다', () => {
    expect(ledStale(at(420), 12_580)).toBe(false);
    expect(ledStale(at(420), 12_581)).toBe(true);
  });
  it('쓸 수 있는 읽기 = 3초 안 + 설정 있음', () => {
    expect(ledUsable(at(420), 10_000)).toBe(true);
    expect(ledUsable({ st: { ...st, configured: false }, receivedAt: 10_000 }, 10_000)).toBe(false);
  });
});

describe('ledNow — 읽기가 말하는 지금 상태', () => {
  const st = normalizeLedBottom(RESP)!;
  const at = (p: Partial<typeof st>): LedRead => ({ st: { ...st, ...p }, receivedAt: 10_000 });
  it('설정 있음이면 그 값', () => {
    expect(ledNow(at({}), 10_000)?.right.mode).toBe('blink');
    expect(ledNow(at({}), 10_000)?.left.rgb).toEqual([0, 127, 0]);
  });
  it('부팅 뒤 설정 전(configured false)이면 양쪽 꺼짐 — FD 실기 12-21 실측 actual 0,0,0. 블록에 남은 값을 믿지 않는다', () => {
    const r = at({ configured: false });
    expect(ledNow(r, 10_000)).toEqual({ right: LED_OFF, left: LED_OFF });
  });
  it('못 읽음·낡음이면 null', () => {
    expect(ledNow(null, 10_000)).toBeNull();
    expect(ledNow(at({ ageMs: -1, configured: false }), 10_000)).toBeNull();
    expect(ledNow(at({ ageMs: 5200 }), 10_000)).toBeNull();
  });
});

describe('ledOldIfFw — 옛 IF 펌웨어 안내(계약 ③ if_fw)', () => {
  const st = normalizeLedBottom(RESP)!;
  const at = (ageMs: number, ifFw: number): LedRead => ({ st: { ...st, ageMs, configured: ageMs >= 0, ifFw }, receivedAt: 10_000 });
  it('읽지 못함이고 버전이 0xB6 보다 옛것이면 그 버전', () => {
    expect(LED_MIN_IF_FW).toBe(261005);
    expect(ledOldIfFw(at(-1, 261003), 10_000)).toBe(261003);
    expect(ledOldIfFw(at(5200, 261004), 10_000)).toBe(261004);
  });
  it('새 펌웨어인데 답이 없거나(STANDBY) 버전을 모르면 null — 그때는 읽지 못함 그대로', () => {
    expect(ledOldIfFw(at(-1, 261005), 10_000)).toBeNull();
    expect(ledOldIfFw(at(-1, 261007), 10_000)).toBeNull();
    expect(ledOldIfFw(at(-1, 0), 10_000)).toBeNull();
    expect(ledOldIfFw(null, 10_000)).toBeNull();
  });
  it('읽고 있는 동안에는 지난 버전이 옛것이어도 null — 업데이트 뒤 남은 값으로 안내하지 않는다', () => {
    expect(ledOldIfFw(at(400, 261003), 10_000)).toBeNull();
  });
});

describe('ledField — 입력 칸', () => {
  it('숫자만 받는다 — 빈 칸·공백·소수·지수는 NaN', () => {
    expect(ledField('12')).toBe(12);
    expect(ledField(' 7 ')).toBe(7);
    for (const bad of ['', ' ', '1.5', '1e2', '-3', 'abc']) expect(ledField(bad)).toBeNaN();
    expect(ledInputError(set({ rgb: [ledField(''), 0, 0] }))).not.toBeNull();
    expect(ledInputError(set({ mode: 'blink', on_ms: 800, off_ms: 800, count: ledField('') }))).not.toBeNull();
  });
});

describe('입력 검사와 PUT 바디', () => {
  it('범위(계약 ③ PUT) — rgb 0~255 정수, 깜빡이기 시간 10~2550, 횟수 0~255', () => {
    expect(ledInputError(set({}))).toBeNull();
    expect(ledInputError(set({ rgb: [0, 256, 0] }))).not.toBeNull();
    expect(ledInputError(set({ rgb: [0, 1.5, 0] }))).not.toBeNull();
    expect(ledInputError(set({ rgb: [0, NaN, 0] }))).not.toBeNull();
    expect(ledInputError(set({ mode: 'blink', on_ms: 800, off_ms: 800 }))).toBeNull();
    expect(ledInputError(set({ mode: 'blink', on_ms: 9, off_ms: 800 }))).not.toBeNull();
    expect(ledInputError(set({ mode: 'blink', on_ms: 800, off_ms: 2551 }))).not.toBeNull();
    expect(ledInputError(set({ mode: 'blink', on_ms: 800, off_ms: 800, count: 256 }))).not.toBeNull();
    expect(ledInputError(set({ mode: 'on', on_ms: 0, count: 999 }))).toBeNull();
  });
  it('바디 — 깜빡이기가 아니면 시간·횟수 0, 깜빡임 시간은 10 ms 단위', () => {
    expect(ledPutBody('both', set({ on_ms: 500, count: 9 }))).toEqual({ side: 'both', mode: 'on', rgb: [0, 127, 0], on_ms: 0, off_ms: 0, count: 0 });
    expect(ledPutBody('right', set({ mode: 'blink', on_ms: 804, off_ms: 1005, count: 3 })))
      .toEqual({ side: 'right', mode: 'blink', rgb: [0, 127, 0], on_ms: 800, off_ms: 1010, count: 3 });
    expect(roundBlinkMs(2554)).toBe(2550);
    expect(roundBlinkMs(1)).toBe(10);
  });
});

describe('verifyLed — [적용] 확인', () => {
  const blink = set({ mode: 'blink', rgb: [0, 255, 0], on_ms: 800, off_ms: 800 });
  it('같은 설정이면 same — 깜빡임 시간은 IF 의 10 ms 단위로 비교한다', () => {
    expect(verifyLed(blink, rep(blink))).toBe('same');
    expect(verifyLed({ ...blink, on_ms: 803 }, rep(blink))).toBe('same');
    expect(sameLed(set({ count: 5 }), set({}))).toBe(true);
  });
  it('옛 값을 보면 differs — 곧바로 한 번만 읽으면 이게 나온다', () => {
    expect(verifyLed(blink, rep(set({})))).toBe('differs');
    expect(verifyLed(blink, rep({ ...blink, rgb: [0, 254, 0] }))).toBe('differs');
  });
  it('횟수 있는 깜빡임이 벌써 끝나 꺼 두기(색은 남음)면 finished — 계약 ① 규칙 5', () => {
    const three = { ...blink, count: 3 };
    expect(verifyLed(three, rep({ mode: 'off', rgb: [0, 255, 0] }))).toBe('finished');
    expect(verifyLed(three, rep({ mode: 'off', rgb: [0, 0, 0] }))).toBe('differs');
    expect(verifyLed(blink, rep({ mode: 'off', rgb: [0, 255, 0] }))).toBe('differs');
  });
  it('옛 명령(0xB5)으로 바뀌어 있으면 값이 같아 보여도 differs', () => {
    expect(verifyLed(blink, rep({ ...blink, legacy: true }))).toBe('differs');
  });
});

describe('judgeApply — [적용] 판정은 PUT 뒤에 IF 가 알려 준 읽기로만', () => {
  const putAt = 100_000;
  const base = normalizeLedBottom(RESP)!;
  const readAt = (dt: number, right: LedReport, age = 50, configured = true): LedRead =>
    ({ st: { ...base, ageMs: age, configured, right }, receivedAt: putAt + dt + age });
  const sent = set({ rgb: [255, 0, 0] });
  const old = rep(set({}));
  it('PUT 전의 읽기는 빼고, PUT 뒤 읽기가 없으면 unknown', () => {
    expect(judgeApply(sent, ['right'], putAt, [readAt(-200, rep(sent))], null)).toBe('unknown');
    expect(judgeApply(sent, ['right'], putAt, [], null)).toBe('unknown');
  });
  it('마지막 유효 읽기로 정한다 — 옛 값을 본 뒤 새 값이면 same, 그 반대면 differs', () => {
    expect(judgeApply(sent, ['right'], putAt, [readAt(20, old), readAt(320, rep(sent))], null)).toBe('same');
    expect(judgeApply(sent, ['right'], putAt, [readAt(20, rep(sent)), readAt(320, old)], null)).toBe('differs');
  });
  it('유효한 읽기 뒤에 3초 넘은 읽기만 오면 그 앞 읽기로, 처음부터 3초 넘었으면 unknown', () => {
    expect(judgeApply(sent, ['right'], putAt, [readAt(20, old, 5200)], null)).toBe('unknown');
    expect(judgeApply(sent, ['right'], putAt, [readAt(20, rep(sent)), readAt(320, old, 5200)], null)).toBe('same');
  });
  it('설정 없음(IF 재부팅)이면 differs', () => {
    expect(judgeApply(sent, ['right'], putAt, [readAt(20, rep(sent), 50, false)], null)).toBe('differs');
  });
  it('finished 는 PUT 직전에 이미 "꺼 두기 + 같은 색"이 아니었던 LED 만 — 반영 안 된 옛 끝난 깜빡임을 성공으로 읽지 않는다', () => {
    const three = set({ mode: 'blink', rgb: [0, 255, 0], on_ms: 100, off_ms: 100, count: 3 });
    const done = rep({ mode: 'off', rgb: [0, 255, 0] });
    const wasDone = readAt(-500, done);
    const wasOn = readAt(-500, rep(set({})));
    expect(judgeApply(three, ['right'], putAt, [readAt(300, done), readAt(900, done)], wasDone)).toBe('differs');
    expect(judgeApply(three, ['right'], putAt, [readAt(300, done)], wasOn)).toBe('finished');
    expect(judgeApply(three, ['right'], putAt, [readAt(300, done)], null)).toBe('finished');
    expect(judgeApply(three, ['right'], putAt, [readAt(300, rep(three))], wasDone)).toBe('same');
  });
  it('양쪽이면 둘 다 맞아야 same', () => {
    const r: LedRead = { st: { ...base, ageMs: 50, right: rep(sent), left: old }, receivedAt: putAt + 400 };
    expect(judgeApply(sent, ['right', 'left'], putAt, [r], null)).toBe('differs');
    expect(judgeApply(sent, ['right'], putAt, [r], null)).toBe('same');
  });
});

describe('ledChoiceOf — 일반 사용자(L1) 목록의 어느 항목인가', () => {
  it('꺼 두기는 색과 무관하게 off, 추천 설정은 그 key, 목록에 없는 값은 ""', () => {
    expect(ledChoiceOf(LED_OFF)).toBe('off');
    expect(ledChoiceOf(set({ mode: 'off', rgb: [9, 9, 9] }))).toBe('off');
    expect(ledChoiceOf(set({ rgb: [0, 127, 0] }))).toBe('green');
    expect(ledChoiceOf(set({ mode: 'blink', rgb: [0, 255, 0], on_ms: 804, off_ms: 800 }))).toBe('greenBlink');
    expect(ledChoiceOf(set({ mode: 'blink', rgb: [0, 255, 0], on_ms: 800, off_ms: 800, count: 3 }))).toBe('');
    expect(ledChoiceOf(set({ rgb: [255, 128, 0] }))).toBe('');
    for (const p of LED_PRESETS) expect(ledChoiceOf(p.s)).toBe(p.key);
  });
});

describe('추천 설정 — 결정표(2026-08-18 "RBQ 실 적용")', () => {
  it('값이 결정표와 같고 입력 검사를 통과한다', () => {
    const by = Object.fromEntries(LED_PRESETS.map((p) => [p.key, p.s]));
    expect(by.red).toMatchObject({ mode: 'on', rgb: [255, 0, 0] });
    expect(by.green).toMatchObject({ mode: 'on', rgb: [0, 127, 0] });
    expect(by.blue).toMatchObject({ mode: 'on', rgb: [0, 0, 127] });
    expect(by.greenBlink).toMatchObject({ mode: 'blink', rgb: [0, 255, 0], on_ms: 800, off_ms: 800, count: 0 });
    expect(by.blueBlink).toMatchObject({ mode: 'blink', rgb: [0, 0, 255], on_ms: 800, off_ms: 800, count: 0 });
    expect(by.white).toMatchObject({ mode: 'on', rgb: [28, 64, 28] });
    for (const p of LED_PRESETS) expect(ledInputError(p.s)).toBeNull();
    expect(new Set(LED_PRESETS.map((p) => p.key)).size).toBe(LED_PRESETS.length);
  });
});

describe('3D 표시 — IF 펌웨어(led_cmd.c) 동작 그대로', () => {
  const blink = set({ mode: 'blink', rgb: [0, 255, 0], on_ms: 800, off_ms: 800, count: 0 });
  const live = (right: Partial<LedReport>, at = 10_000): LedRead => ({
    st: { ageMs: 0, configured: true, ifFw: 0, presets: [], preset: null, right: rep({ ...blink, actual: [0, 255, 0], ...right }), left: rep({ mode: 'off', rgb: [0, 0, 0] }) },
    receivedAt: at,
  });

  it('시계 — 모드·시간·횟수가 바뀌면 새로 시작, 색만 바뀌면 위상을 둔다(규칙 2·3)', () => {
    const a = ledTrackNext(null, blink, 1000, null);
    expect(a.since).toBe(1000);
    expect(ledTrackNext(a, { ...blink, rgb: [255, 0, 0] }, 5000, null).since).toBe(1000);
    expect(ledTrackNext(a, { ...blink, on_ms: 500 }, 5000, null).since).toBe(5000);
    expect(ledTrackNext(a, { ...blink, on_ms: 500 }, 5000, 4700).since).toBe(4700);
  });

  it('끝난 깜빡임(보고 off)에 같은 설정이 다시 오면 새로 시작(규칙 5)', () => {
    const done = ledTrackNext(null, { ...blink, mode: 'off' }, 1000, null);
    expect(ledTrackNext(done, blink, 9000, null).since).toBe(9000);
  });

  it('깜빡임 — 켜짐부터, 한 주기 = on + off + 1 ms', () => {
    const tr = { s: blink, since: 10_000 };
    const r = live({});
    expect(ledShownAt(r, tr, 'right', 10_000)).toEqual([0, 255, 0]);
    expect(ledShownAt(r, tr, 'right', 10_799)).toEqual([0, 255, 0]);
    expect(ledShownAt(r, tr, 'right', 10_800)).toBeNull();
    expect(ledShownAt(r, tr, 'right', 11_600)).toBeNull();
    expect(ledShownAt(r, tr, 'right', 11_601)).toEqual([0, 255, 0]);
  });

  it('횟수가 끝나면 꺼짐 — 보고가 off 로 바뀌기 전에도', () => {
    const r = live({ count: 2 });
    const tr = { s: { ...blink, count: 2 }, since: 10_000 };
    expect(ledShownAt(r, tr, 'right', 10_000 + 1601 + 100)).toEqual([0, 255, 0]);
    expect(ledShownAt(r, tr, 'right', 10_000 + 2 * 1601 + 100)).toBeNull();
  });

  it('색은 W 제한 뒤 실제 출력(actual) — 켜 두기 G 100% 는 11초 뒤 어두워진다', () => {
    const r = live({ mode: 'on', on_ms: 0, off_ms: 0, rgb: [0, 255, 0], actual: [0, 133, 0] });
    expect(ledShownAt(r, null, 'right', 10_000)).toEqual([0, 133, 0]);
  });

  it('꺼짐·읽지 못함(3초 넘음)·설정 없음·시계와 다른 설정이면 그리지 않는다', () => {
    const tr = { s: blink, since: 10_000 };
    expect(ledShownAt(live({}), tr, 'left', 10_000)).toBeNull();
    expect(ledShownAt(live({}), tr, 'right', 13_001)).toBeNull();
    expect(ledShownAt({ ...live({}), st: { ...live({}).st, configured: false } }, tr, 'right', 10_000)).toBeNull();
    expect(ledShownAt(live({ on_ms: 500 }), tr, 'right', 10_000)).toBeNull();
  });

  it('화면 색 — 추천 흰색(R28·G64·B28)은 흰색, 순색은 순색, 밝기는 √듀티로 완만하게', () => {
    const w = ledDisplay([28, 64, 28]);
    expect(w.color.map((v) => Math.round(v * 100))).toEqual([100, 100, 100]);
    expect(ledDisplay([255, 0, 0]).color).toEqual([1, 0, 0]);
    expect(ledDisplay([255, 0, 0]).k).toBeCloseTo(1);
    expect(ledDisplay([0, 127, 0]).k).toBeCloseTo(0.81, 2);
    expect(ledDisplay([0, 0, 0]).k).toBe(0);
  });
});

describe('제어 화면 라이트 — 색·밝기·빠르기', () => {
  const all: LightChoice[] = [];
  for (const color of LIGHT_COLORS) for (let pct = 10; pct <= 100; pct += 10) for (const blink of [false, true])
    for (const speed of ['slow', 'normal', 'fast'] as LightSpeed[]) if (blink || speed === 'normal') all.push({ color, pct, blink, speed });

  it('밝기 100% 는 추천 설정(시험한 값) 그대로이고 어떤 조합도 그보다 밝지 않다 — W 제한이 계산으로만 막아서', () => {
    const rgbs = (modes: string[]) => LED_PRESETS.filter((p) => modes.includes(p.s.mode)).map((p) => p.s.rgb.join());
    for (const color of LIGHT_COLORS) {
      expect(rgbs(['on'])).toContain(LIGHT_MAX[color].on.join());
      expect(rgbs(['on', 'blink'])).toContain(LIGHT_MAX[color].blink.join());
    }
    for (const c of all) {
      const s = lightSetting(c);
      expect(ledInputError(s)).toBeNull();
      s.rgb.forEach((v, ch) => expect(v).toBeLessThanOrEqual(LIGHT_MAX[c.color][c.blink ? 'blink' : 'on'][ch]));
    }
  });

  it('로봇 설정을 다시 고른 것으로 읽는다(창이 로봇 값으로 열린다)', () => {
    for (const c of all) expect(lightChoiceOf(lightSetting(c))).toEqual(c);
  });

  it('추천 설정은 100% 로 읽히고, 꺼짐·직접 넣은 색·횟수 있는 깜빡임은 못 읽는다', () => {
    expect(lightChoiceOf(LED_PRESETS.find((p) => p.key === 'white')!.s)).toEqual({ color: 'white', pct: 100, blink: false, speed: 'normal' });
    expect(lightChoiceOf(LED_PRESETS.find((p) => p.key === 'greenBlink')!.s)).toEqual({ color: 'green', pct: 100, blink: true, speed: 'normal' });
    expect(lightChoiceOf(LED_OFF)).toBeNull();
    expect(lightChoiceOf({ mode: 'on', rgb: [255, 255, 0], on_ms: 0, off_ms: 0, count: 0 })).toBeNull();
    expect(lightChoiceOf({ mode: 'blink', rgb: [255, 0, 0], on_ms: 800, off_ms: 800, count: 3 })).toBeNull();
  });

  it('밝기는 10% 단위·10~100', () => {
    expect([lightPct(0), lightPct(44), lightPct(46), lightPct(130)]).toEqual([10, 40, 50, 100]);
  });
});

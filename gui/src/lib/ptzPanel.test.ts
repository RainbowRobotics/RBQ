import { describe, it, expect } from 'vitest';
import {
  parsePtzState, classifyPtzState, ptzStatusLine, zoomText, dayNightKey, focusResendDue, FOCUS_RESEND_MS,
  addPreset, renamePreset, removePreset, MAX_PRESETS, PRESET_NAME_MAX, boxBounds, type PtzState,
} from './ptzPanel';

const full = {
  online: true, rest: true, pan: 0.5, tilt: -0.2, zoom: 3, dayNight: 'Auto', focus: 'SimpleFocus',
  error: { code: 604, what: 'Invalid', cmd: 'zoom', age: 2 }, updatedAgeMs: 100,
};

describe('parsePtzState / classifyPtzState', () => {
  it('reads every field of a new robot', () => {
    expect(parsePtzState(full)).toEqual({
      online: true, rest: true, pan: 0.5, tilt: -0.2, zoom: 3, dayNight: 'Auto', focus: 'SimpleFocus',
      error: { code: 604, what: 'Invalid', cmd: 'zoom', age: 2 },
    });
  });
  it('missing fields are unknown, not false', () => {
    expect(parsePtzState({})).toEqual({
      online: true, rest: true, pan: null, tilt: null, zoom: null, dayNight: null, focus: null, error: null,
    });
    expect(parsePtzState({ zoom: 'x', pan: NaN, error: null })?.zoom).toBeNull();
    expect(parsePtzState({ pan: NaN })?.pan).toBeNull();
  });
  it('non-objects are not a state', () => {
    expect(parsePtzState(null)).toBeNull();
    expect(parsePtzState('OK')).toBeNull();
  });
  it('404 = old robot, 503 = head gone, others = error', () => {
    expect(classifyPtzState(404, null)).toEqual({ kind: 'unsupported' });
    expect(classifyPtzState(503, { error: 'no_ptz' })).toEqual({ kind: 'gone' });
    expect(classifyPtzState(401, null)).toEqual({ kind: 'error' });
    expect(classifyPtzState(200, null)).toEqual({ kind: 'error' });
    expect(classifyPtzState(200, full).kind).toBe('ok');
  });
});

describe('ptzStatusLine', () => {
  const ok = parsePtzState({ ...full, error: null }) as PtzState;
  it('nothing to say on a healthy camera or an unknown state', () => {
    expect(ptzStatusLine({ gone: false, state: ok, sendFailed: false })).toBeNull();
    expect(ptzStatusLine({ gone: false, state: null, sendFailed: false })).toBeNull();
  });
  it('head gone wins over everything', () => {
    expect(ptzStatusLine({ gone: true, state: null, sendFailed: true })?.key).toBe('PTZ 연결 안 됨');
    expect(ptzStatusLine({ gone: false, state: { ...ok, online: false }, sendFailed: false })?.key).toBe('PTZ 연결 안 됨');
  });
  it('send failure, then camera down, then refusal', () => {
    expect(ptzStatusLine({ gone: false, state: { ...ok, rest: false }, sendFailed: true })?.key).toBe('PTZ 명령을 보내지 못했습니다');
    expect(ptzStatusLine({ gone: false, state: { ...ok, rest: false }, sendFailed: false })?.key).toBe('카메라 응답 없음');
    expect(ptzStatusLine({ gone: false, state: parsePtzState(full), sendFailed: false }))
      .toEqual({ key: '카메라가 명령을 거절했습니다({code})', code: 604 });
  });
  it('transport errors are a failure, stale errors are hidden', () => {
    const err = (code: number, age: number) => ({ ...ok, error: { code, what: '', cmd: 'zoom', age } });
    expect(ptzStatusLine({ gone: false, state: err(28, 1), sendFailed: false })?.key).toBe('카메라 명령이 실패했습니다');
    expect(ptzStatusLine({ gone: false, state: err(604, 30), sendFailed: false })).toBeNull();
  });
});

describe('focusResendDue', () => {
  it('resends a held focus every second, never when released', () => {
    expect(focusResendDue(1, 1000, 1000 + FOCUS_RESEND_MS - 1)).toBe(false);
    expect(focusResendDue(1, 1000, 1000 + FOCUS_RESEND_MS)).toBe(true);
    expect(focusResendDue(2, 0, 5000)).toBe(true);
    expect(focusResendDue(0, 0, 5000)).toBe(false);
  });
});

describe('zoomText / dayNightKey', () => {
  it('one decimal under 10x', () => {
    expect(zoomText(1)).toBe('1.0x');
    expect(zoomText(5.26)).toBe('5.3x');
    expect(zoomText(12.4)).toBe('12x');
    expect(zoomText(32)).toBe('32x');
  });
  it('maps camera modes, passes unknown ones through', () => {
    expect(dayNightKey('Auto')).toBe('자동');
    expect(dayNightKey('Color')).toBe('주간');
    expect(dayNightKey('BW')).toBe('야간');
    expect(dayNightKey('Schedule')).toBe('Schedule');
  });
});

describe('presets', () => {
  const at = { pan: 0.1, tilt: 0.2, zoom: 8 };
  it('saves the current position with the smallest free number', () => {
    const a = addPreset([], at)!;
    expect(a).toEqual([{ name: '1', ...at }]);
    const b = addPreset(addPreset(a, at)!, at)!;
    const gap = removePreset(b, 1);
    expect(addPreset(gap, at)!.map((p) => p.name)).toEqual(['1', '3', '2']);
  });
  it('refuses when full or the position is unknown', () => {
    let l: ReturnType<typeof addPreset> = [];
    for (let i = 0; i < MAX_PRESETS; i++) l = addPreset(l!, at);
    expect(l).toHaveLength(MAX_PRESETS);
    expect(addPreset(l!, at)).toBeNull();
    expect(addPreset([], null)).toBeNull();
    expect(addPreset([], { pan: 0, tilt: null, zoom: 1 })).toBeNull();
  });
  it('clamps zoom to the camera range', () => {
    expect(addPreset([], { pan: 0, tilt: 0, zoom: 40 })![0].zoom).toBe(32);
    expect(addPreset([], { pan: 0, tilt: 0, zoom: 0.5 })![0].zoom).toBe(1);
  });
  it('rename trims and caps, ignores empty names and bad indexes', () => {
    const l = addPreset([], at)!;
    expect(renamePreset(l, 0, '  문 앞  ')[0].name).toBe('문 앞');
    expect(renamePreset(l, 0, 'x'.repeat(30))[0].name).toHaveLength(PRESET_NAME_MAX);
    expect(renamePreset(l, 0, '   ')).toBe(l);
    expect(renamePreset(l, 5, 'a')).toBe(l);
  });
});

describe('boxBounds — 띠가 늘 잡히는 곳에 남는다(11-30 사용자: 밖으로 끌면 못 돌아옴)', () => {
  const b = boxBounds(1280, 800, 440, 690, 400, 52, 8, 56);
  it('네 방향 모두 화면 가장자리, 위는 상단 바 아래', () => {
    expect(440 + b.minX).toBe(8);
    expect(440 + b.maxX + 400).toBe(1280 - 8);
    expect(690 + b.minY).toBe(56);
    expect(690 + b.maxY + 52).toBe(800 - 8);
  });
  it('띠가 화면보다 크면 범위가 뒤집히지 않는다', () => {
    const t = boxBounds(300, 300, 0, 100, 400, 400, 8, 56);
    expect(t.maxX).toBeGreaterThanOrEqual(t.minX);
    expect(t.maxY).toBeGreaterThanOrEqual(t.minY);
  });
  it('기본 자리 그대로(0,0)는 늘 범위 안이다', () => {
    for (const [W, H, ox, oy, w, h] of [[1280, 800, 440, 690, 400, 52], [915, 412, 290, 58, 330, 44], [1440, 900, 520, 790, 400, 52]]) {
      const r = boxBounds(W, H, ox, oy, w, h, 8, 56);
      expect(r.minX).toBeLessThanOrEqual(0); expect(r.maxX).toBeGreaterThanOrEqual(0);
      expect(r.minY).toBeLessThanOrEqual(0); expect(r.maxY).toBeGreaterThanOrEqual(0);
    }
  });
});

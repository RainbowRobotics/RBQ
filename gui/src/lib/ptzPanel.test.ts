import { describe, it, expect } from 'vitest';
import {
  parsePtzState, classifyPtzState, ptzStatusLine, zoomText, dayNightKey, focusResendDue, FOCUS_RESEND_MS,
  addPreset, renamePreset, removePreset, movePreset, presetSummary, MAX_PRESETS, PRESET_NAME_MAX, boxBounds, barRange, clampBar, sideDockUp, type PtzState,
  osdTitle, osdTitleInts, shownToggle, TOGGLE_PENDING_MS, backlightOn, defogOn, wbIndex, imageInts, autoFocusOn, detectOn, eventChips,
  maskReq, MAX_MASKS, maskLabel, maskOnScreen,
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
      settings: false, digitalZoom: null, osd: null, model: null, firmware: null,
      image: false, backlight: null, defog: null, whiteBalance: null, focusMode: null, detect: null, events: null, eventActions: null, masks: null, alarmSound: null, track: null,
    });
  });
  it('missing fields are unknown, not false', () => {
    expect(parsePtzState({})).toEqual({
      online: true, rest: true, pan: null, tilt: null, zoom: null, dayNight: null, focus: null, error: null,
      settings: false, digitalZoom: null, osd: null, model: null, firmware: null,
      image: false, backlight: null, defog: null, whiteBalance: null, focusMode: null, detect: null, events: null, eventActions: null, masks: null, alarmSound: null, track: null,
    });
    expect(parsePtzState({ zoom: 'x', pan: NaN, error: null })?.zoom).toBeNull();
    expect(parsePtzState({ pan: NaN })?.pan).toBeNull();
  });
  it('camera settings — the keys mark a robot that knows them, null values are unknown', () => {
    const st = parsePtzState({ ...full, digitalZoom: true, osd: false, model: 'XNZ-L6320AG', firmware: '2.21.00_20241202_R19' })!;
    expect(st).toMatchObject({ settings: true, digitalZoom: true, osd: false, model: 'XNZ-L6320AG', firmware: '2.21.00_20241202_R19' });
    expect(parsePtzState({ ...full, digitalZoom: null, osd: null, model: null, firmware: null }))
      .toMatchObject({ settings: true, digitalZoom: null, osd: null, model: null, firmware: null });
    expect(parsePtzState({ ...full, digitalZoom: 'True', model: '' })).toMatchObject({ digitalZoom: null, model: null });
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
  it('keeps up to 12 positions (user 12-01)', () => {
    expect(MAX_PRESETS).toBe(12);
  });
  it('movePreset swaps with the neighbour — patrol order is list order; ends and bad indexes leave it', () => {
    const l = ['a', 'b', 'c'].map((name) => ({ name, ...at }));
    expect(movePreset(l, 1, -1).map((p) => p.name)).toEqual(['b', 'a', 'c']);
    expect(movePreset(l, 1, 1).map((p) => p.name)).toEqual(['a', 'c', 'b']);
    expect(movePreset(l, 0, -1)).toBe(l);
    expect(movePreset(l, 2, 1)).toBe(l);
    expect(movePreset(l, 7, -1)).toBe(l);
  });
  it('removePreset takes a middle one out and keeps the order of the rest', () => {
    const l = ['a', 'b', 'c', 'd'].map((name) => ({ name, ...at }));
    expect(removePreset(l, 2).map((p) => p.name)).toEqual(['a', 'b', 'd']);
  });
  it('presetSummary: pan + = left (◀), tilt + = up (▲), degrees rounded, zoom like the bar', () => {
    const d = Math.PI / 180;
    expect(presetSummary({ name: 'x', pan: 12 * d, tilt: 5 * d, zoom: 8 })).toBe('◀12° ▲5° · 8.0x');
    expect(presetSummary({ name: 'x', pan: -30.4 * d, tilt: -2.6 * d, zoom: 16 })).toBe('▶30° ▼3° · 16x');
    expect(presetSummary({ name: 'x', pan: 0.2 * d, tilt: 0, zoom: 1 })).toBe('0° 0° · 1.0x');
  });
});

describe('sideDockUp — 띠가 아래 옆 도크와 겹치면 그 위로', () => {
  const left = { edge: 344, up: 160 }, right = { edge: 344, up: 64 }, none = { edge: 0, up: 0 };
  it('태블릿 1078: 왼쪽 도크와 겹쳐 그 윗변까지 올린다', () => expect(sideDockUp(1078, 459, [left, right])).toBe(160));
  it('1400: 양옆이 비어 그대로', () => expect(sideDockUp(1400, 459, [left, right])).toBe(0));
  it('접은 띠는 좁아 그대로', () => expect(sideDockUp(1078, 110, [left, right])).toBe(0));
  it('도크가 없는 화면', () => expect(sideDockUp(600, 459, [none, none])).toBe(0));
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

describe('clampBar — 띠를 어디로 끌어도 카드·조이스틱·아래 도크에 안 가린다', () => {
  const [W, H, ox, oy, w, h] = [1280, 800, 411, 630, 459, 50];
  const blocks = [
    { side: 'left' as const, edge: 96, top: 68, bottom: 396 }, { side: 'right' as const, edge: 96, top: 68, bottom: 340 },
    { side: 'left' as const, edge: 182, top: 620, bottom: 800 }, { side: 'right' as const, edge: 182, top: 620, bottom: 800 },
  ];
  const b = barRange(boxBounds(W, H - 80, ox, oy, w, h, 8, 56), W, H, ox, oy, w, h, 8, 112, blocks);
  const at = (x: number, y: number) => { const p = clampBar(b, x - ox, y - oy); return { x: ox + p.x, y: oy + p.y }; };
  it('기본 자리는 그대로', () => expect(clampBar(b, 0, 0)).toEqual({ x: 0, y: 0 }));
  it('오른쪽 아래 구석 → 조이스틱 왼쪽, 도크 위', () => expect(at(2000, 2000)).toEqual({ x: 1280 - 182 - 8 - 459, y: 630 }));
  it('왼쪽 위 구석 → 카드 오른쪽', () => expect(at(-500, -500)).toEqual({ x: 104, y: 56 }));
  it('카드와 조이스틱 사이에서는 오른쪽 끝까지 간다', () => expect(at(2000, 450).x).toBe(1280 - 8 - 459));
  it('어디로 끌어도 덮는 것과 안 겹친다', () => {
    for (let x = -200; x <= 1400; x += 40) for (let y = -100; y <= 900; y += 20) {
      const p = at(x, y);
      for (const k of blocks) {
        const inX = k.side === 'left' ? p.x < k.edge : p.x + w > W - k.edge;
        expect(inX && p.y + h > k.top && p.y < k.bottom).toBe(false);
      }
    }
  });
  it('띠가 들어갈 틈이 없으면 기본 자리로 붙는다', () => {
    const n = barRange(boxBounds(500, 360, 20, 58, 459, 50, 8, 56), 500, 360, 20, 58, 459, 50, 8, 96, [{ side: 'left', edge: 70, top: 60, bottom: 200 }, { side: 'right', edge: 70, top: 60, bottom: 200 }]);
    expect(clampBar(n, 300, 0).x).toBe(0);
    expect(clampBar(n, -300, 0).x).toBe(0);
  });
});

describe('camera settings', () => {
  it('osdTitle keeps what the camera font has, 17 chars, else RBQ — same cases as src/Ptz/tests/sunapi_test.cpp', () => {
    expect(osdTitle('RBQ10-260707')).toBe('RBQ10-260707');
    expect(osdTitle('  로봇 RBQ-10 #3 ')).toBe('RBQ-10 3');
    expect(osdTitle('로봇')).toBe('RBQ');
    expect(osdTitle('')).toBe('RBQ');
    expect(osdTitle('a&OSDType=Date')).toBe('aOSDTypeDate');
    expect(osdTitle('ABCDEFGHIJKLMNOPQRSTUVWXYZ')).toBe('ABCDEFGHIJKLMNOPQ');
    expect(osdTitle('ABCDEFGHIJKLMNOP QRS')).toBe('ABCDEFGHIJKLMNOP');
  });
  it('osdTitleInts packs the name as little-endian bytes, NUL-ended — what the robot reads back as a C string', () => {
    const ints = osdTitleInts('RBQ-10 3');
    expect(ints).toHaveLength(5);
    const dv = new DataView(new ArrayBuffer(20));
    ints.forEach((v, i) => dv.setInt32(i * 4, v, true));
    const bytes = new Uint8Array(dv.buffer);
    const end = bytes.indexOf(0);
    expect(String.fromCharCode(...bytes.slice(0, end))).toBe('RBQ-10 3');
    expect(osdTitleInts(osdTitle('ABCDEFGHIJKLMNOPQRSTUVWXYZ')).every((v) => Number.isInteger(v))).toBe(true);
    expect(new Uint8Array(new Int32Array(osdTitleInts('ABCDEFGHIJKLMNOPQ')).buffer)[17]).toBe(0);
  });
  it('shownToggle shows the pressed value until the camera has had time to answer', () => {
    const p = { v: true, at: 1000 };
    expect(shownToggle(false, p, 1000 + TOGGLE_PENDING_MS - 1)).toBe(true);
    expect(shownToggle(false, p, 1000 + TOGGLE_PENDING_MS)).toBe(false);
    expect(shownToggle(null, null, 0)).toBeNull();
    expect(shownToggle(true, null, 0)).toBe(true);
  });
  it('picture — backlight key marks a robot that knows 12018/12019; camera values map to the controls', () => {
    expect(parsePtzState({ ...full, backlight: 'WDR', defog: 'Off', whiteBalance: 'Indoor' }))
      .toMatchObject({ image: true, backlight: 'WDR', defog: 'Off', whiteBalance: 'Indoor' });
    expect(parsePtzState({ ...full, backlight: null, defog: null, whiteBalance: null })).toMatchObject({ image: true, backlight: null });
    expect(backlightOn('WDR')).toBe(true);
    expect(backlightOn('BLC')).toBe(false);
    expect(backlightOn(null)).toBeNull();
    expect(defogOn('Off')).toBe(false);
    expect(defogOn('Manual')).toBe(true);
    expect(defogOn(null)).toBeNull();
    expect(wbIndex('ATW')).toBe(0);
    expect(wbIndex('Outdoor')).toBe(2);
    expect(wbIndex('Mercury')).toBe(-1);
    expect(wbIndex(null)).toBe(-1);
  });
  it('imageInts sends only the one change, the rest -1 (robot leaves them as they are)', () => {
    expect(imageInts({ backlight: true })).toEqual([1, -1, -1, 0]);
    expect(imageInts({ defog: false })).toEqual([-1, 0, -1, 0]);
    expect(imageInts({ wb: 2 })).toEqual([-1, -1, 2, 0]);
    expect(imageInts({ wb: 3 })).toEqual([-1, -1, -1, 0]);
    expect(imageInts({})).toEqual([-1, -1, -1, 0]);
  });
  it('imageInts focus: 4th int = mode + 1 so an old app (3 ints → 0) never changes the focus mode', () => {
    expect(imageInts({ autoFocus: false })).toEqual([-1, -1, -1, 1]);
    expect(imageInts({ autoFocus: true })).toEqual([-1, -1, -1, 2]);
  });
  it('imageInts detection: ints 4..8 = motion, face, faceMark, tamper, defocus — 0 leave, 1 off, 2 on', () => {
    expect(imageInts({ detect: { face: true } })).toEqual([-1, -1, -1, 0, 0, 2, 0, 0, 0]);
    expect(imageInts({ detect: { motion: false, defocus: true } })).toEqual([-1, -1, -1, 0, 1, 0, 0, 0, 2]);
  });
  it('detectOn reads the five-letter robot string; ? and missing are unknown', () => {
    expect(detectOn('10?01', 'motion')).toBe(true);
    expect(detectOn('10?01', 'face')).toBe(false);
    expect(detectOn('10?01', 'faceMark')).toBeNull();
    expect(detectOn('10?01', 'defocus')).toBe(true);
    expect(detectOn(null, 'motion')).toBeNull();
  });
  it('eventChips: face/audio/fog always, motion/tamper/defocus only while the camera and robot stand still', () => {
    const all = 1 | 2 | 4 | 8 | 16 | 32;
    expect(eventChips(all, false)).toEqual(['motion', 'face', 'tamper', 'defocus', 'audio', 'fog']);
    expect(eventChips(all, true)).toEqual(['face', 'audio', 'fog']);
    expect(eventChips(0, false)).toEqual([]);
    expect(eventChips(null, false)).toEqual([]);
    expect(eventChips(-1, false)).toEqual([]);
  });
  it('reads detect and events from robots that send them', () => {
    const s = parsePtzState({ backlight: 'Off', detect: '01000', events: 2 });
    expect(s?.detect).toBe('01000');
    expect(s?.events).toBe(2);
  });
  it('autoFocusOn: only Manual is off — OneShot (factory) and Auto both focus by themselves', () => {
    expect(autoFocusOn('Manual')).toBe(false);
    expect(autoFocusOn('Auto')).toBe(true);
    expect(autoFocusOn('OneShot')).toBe(true);
    expect(autoFocusOn(null)).toBeNull();
  });
  it('reads focusMode only from robots that send it', () => {
    expect(parsePtzState({ backlight: 'Off', focusMode: 'OneShot' })?.focusMode).toBe('OneShot');
    expect(parsePtzState({ backlight: 'Off' })?.focusMode).toBeNull();
  });
  it('reads track — status and box (‰), null on robots without it', () => {
    expect(parsePtzState({ backlight: 'Off', trackStatus: 1, trackBox: [100, 200, 300, 400] })?.track).toEqual({ status: 1, box: [0.1, 0.2, 0.3, 0.4] });
    expect(parsePtzState({ backlight: 'Off', trackStatus: 0 })?.track).toEqual({ status: 0, box: null });
    expect(parsePtzState({ backlight: 'Off' })?.track).toBeNull();
  });
  it('reads alarmSound — empty string is the default beep, missing key is an older robot', () => {
    expect(parsePtzState({ backlight: 'Off', alarmSound: '' })?.alarmSound).toBe('');
    expect(parsePtzState({ backlight: 'Off', alarmSound: 'library/klaxon-r2.wav' })?.alarmSound).toBe('library/klaxon-r2.wav');
    expect(parsePtzState({ backlight: 'Off' })?.alarmSound).toBeNull();
  });
  it('reads eventActions only from robots that send it', () => {
    expect(parsePtzState({ backlight: 'Off', eventActions: 1 })?.eventActions).toBe(1);
    expect(parsePtzState({ backlight: 'Off' })?.eventActions).toBeNull();
  });
  it('reads privacy masks (‰ of the picture, already moved to the current zoom) only from robots that send them', () => {
    expect(parsePtzState({ backlight: 'Off' })?.masks).toBeNull();
    expect(parsePtzState({ backlight: 'Off', masks: [] })?.masks).toEqual([]);
    expect(parsePtzState({ backlight: 'Off', masks: [[3, 100, 200, 500, 1000, 119], [1, 0, 0, 1000, 1000]] })?.masks).toEqual([
      { n: 3, x1: 0.1, y1: 0.2, x2: 0.5, y2: 1, zoom: 11.9 }, { n: 1, x1: 0, y1: 0, x2: 1, y2: 1, zoom: null },
    ]);
    expect(parsePtzState({ backlight: 'Off', masks: [[2, 1, 2, 3, 4, 0]] })?.masks?.[0].zoom).toBeNull();
    expect(parsePtzState({ backlight: 'Off', masks: [[2, 1, 2], 'x', [4, 1, 2, 3, 'a'], [5, 1, 2, 3, 4]] })?.masks).toEqual([
      { n: 5, x1: 0.001, y1: 0.002, x2: 0.003, y2: 0.004, zoom: null },
    ]);
    expect(parsePtzState({ backlight: 'Off', masks: 'x' })?.masks).toBeNull();
  });
  it('maskLabel: the zoom it was drawn at, when known', () => {
    expect(maskLabel({ n: 2, x1: 0, y1: 0, x2: 1, y2: 1, zoom: 11.9 })).toEqual({ key: '가림 {n} · {z}배에서 그림', n: 2, z: '11.9' });
    expect(maskLabel({ n: 1, x1: 0, y1: 0, x2: 1, y2: 1, zoom: 3 })).toEqual({ key: '가림 {n} · {z}배에서 그림', n: 1, z: '3' });
    expect(maskLabel({ n: 4, x1: 0, y1: 0, x2: 1, y2: 1, zoom: null })).toEqual({ key: '가림 {n}', n: 4, z: '' });
  });
  it('maskOnScreen: a mask moved off the picture at this zoom has no box to draw', () => {
    expect(maskOnScreen({ n: 1, x1: 0.2, y1: 0.2, x2: 0.4, y2: 0.5, zoom: 1 })).toBe(true);
    expect(maskOnScreen({ n: 1, x1: 1, y1: 0.2, x2: 1, y2: 0.5, zoom: 8 })).toBe(false);
    expect(maskOnScreen({ n: 1, x1: 0.3, y1: 0, x2: 0.5, y2: 0, zoom: 8 })).toBe(false);
  });
  it('maskReq: rides 12019 — image and detect left as they are, [9] = 1 add (floats = box) or 2 remove (floats[0] = number)', () => {
    const leave = [-1, -1, -1, 0, 0, 0, 0, 0, 0];
    expect(maskReq({ add: [0.8, 0.9, 0.1, 0.2] })).toEqual({ ints: [...leave, 1], floats: [0.1, 0.2, 0.8, 0.9] });
    expect(maskReq({ add: [-0.5, 0.2, 1.5, 0.4] })).toEqual({ ints: [...leave, 1], floats: [0, 0.2, 1, 0.4] });
    expect(maskReq({ remove: 3 })).toEqual({ ints: [...leave, 2], floats: [3] });
    expect(maskReq({ remove: 0 })).toEqual({ ints: [...leave, 2], floats: [0] });
    expect(MAX_MASKS).toBe(8);
  });
});

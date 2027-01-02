import { afterEach, describe, expect, it, vi } from 'vitest';
import { deviceClues, pickLang } from './lang';

afterEach(() => {
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
  vi.resetModules();
});

describe('pickLang — 한국어면 ko, 다른 언어면 en, 단서 순서: 기기 언어 → 선호 언어 목록 → 시간대 → ko', () => {
  it.each([
    ['ko-KR', 'ko'], ['ko', 'ko'], ['KO_kr', 'ko'],
    ['en-US', 'en'], ['ja-JP', 'en'], ['zh-Hans-CN', 'en'], ['de_DE', 'en'],
  ])('기기 언어 %s → %s', (locale, want) => {
    expect(pickLang({ locale, timeZone: 'Asia/Seoul' })).toBe(want);
  });
  it('기기 언어가 없으면 선호 언어 목록의 첫 값', () => {
    expect(pickLang({ locale: '', languages: ['ko-KR', 'en-US'], timeZone: 'America/New_York' })).toBe('ko');
    expect(pickLang({ locale: '', languages: ['', 'fr-FR', 'ko'] })).toBe('en');
  });
  it.each([
    ['Asia/Seoul', 'ko'], ['ROK', 'ko'], ['Asia/Pyongyang', 'ko'],
    ['Asia/Tokyo', 'en'], ['Europe/Berlin', 'en'], ['UTC', 'en'],
  ])('언어 단서가 없으면 시간대 %s → %s', (timeZone, want) => {
    expect(pickLang({ locale: '  ', languages: [], timeZone })).toBe(want);
  });
  it('아무 단서도 없으면 ko(예전 기본)', () => {
    expect(pickLang({})).toBe('ko');
    expect(pickLang({ locale: null, languages: null, timeZone: null })).toBe('ko');
  });
});

describe('deviceClues — Intl 의 로캘·시간대, navigator', () => {
  const intl = (o: object) => vi.spyOn(Intl, 'DateTimeFormat').mockImplementation(
    () => ({ resolvedOptions: () => o }) as unknown as Intl.DateTimeFormat);
  it('Intl 이 주는 로캘·시간대, 웹의 선호 언어 목록', () => {
    intl({ locale: 'ja-JP', timeZone: 'Asia/Tokyo' });
    vi.stubGlobal('navigator', { language: 'ko-KR', languages: ['ko-KR', 'en'] });
    expect(deviceClues()).toEqual({ locale: 'ja-JP', languages: ['ko-KR', 'en'], timeZone: 'Asia/Tokyo' });
  });
  it('Intl 이 없으면(던지면) navigator.language', () => {
    vi.spyOn(Intl, 'DateTimeFormat').mockImplementation(() => { throw new Error('no Intl'); });
    vi.stubGlobal('navigator', { language: 'ko-KR' });
    expect(deviceClues()).toEqual({ locale: 'ko-KR', languages: [], timeZone: '' });
  });
  it('RN 처럼 navigator 에 언어가 없으면 빈 값', () => {
    intl({ timeZone: 'Asia/Seoul' });
    vi.stubGlobal('navigator', { product: 'ReactNative' });
    expect(deviceClues()).toEqual({ locale: '', languages: [], timeZone: 'Asia/Seoul' });
  });
});

describe('처음 시작 — 저장값이 없으면 기기 단서', () => {
  const fresh = async (o: object) => {
    vi.spyOn(Intl, 'DateTimeFormat').mockImplementation(
      () => ({ resolvedOptions: () => o }) as unknown as Intl.DateTimeFormat);
    vi.stubGlobal('navigator', { product: 'ReactNative' });
    const m = await import('./lang');
    return { store: m.useLang.getState().lang, t: m.getLang() };
  };
  it('영어 기기 → en', async () => { expect(await fresh({ locale: 'en-US', timeZone: 'Asia/Seoul' })).toEqual({ store: 'en', t: 'en' }); });
  it('한국어 기기 → ko', async () => { expect(await fresh({ locale: 'ko-KR', timeZone: 'UTC' })).toEqual({ store: 'ko', t: 'ko' }); });
  it('언어 없음 + 서울 → ko, + 도쿄 → en', async () => {
    expect(await fresh({ timeZone: 'Asia/Seoul' })).toEqual({ store: 'ko', t: 'ko' });
    vi.resetModules();
    expect(await fresh({ timeZone: 'Asia/Tokyo' })).toEqual({ store: 'en', t: 'en' });
  });
});

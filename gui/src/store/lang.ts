import { create } from 'zustand';
import { persist, createJSONStorage } from 'zustand/middleware';
import AsyncStorage from '@react-native-async-storage/async-storage';

export type Lang = 'ko' | 'en';

const QUERY_LANG: Lang | null = (() => {
  if (typeof location === 'undefined' || typeof location.search !== 'string') return null;
  const q = new URLSearchParams(location.search).get('lang');
  return q === 'en' || q === 'ko' ? q : null;
})();
function isKorean(tag: string | null | undefined): boolean | null {
  const t = String(tag ?? '').trim().toLowerCase();
  return t ? t.startsWith('ko') : null;
}
const KOREAN_TIME_ZONES = ['asia/seoul', 'rok', 'asia/pyongyang'];

export function pickLang(clues: { locale?: string | null; languages?: readonly string[] | null; timeZone?: string | null }): Lang {
  const byLocale = isKorean(clues.locale);
  if (byLocale !== null) return byLocale ? 'ko' : 'en';
  const byList = isKorean((clues.languages ?? []).find((l) => String(l ?? '').trim()));
  if (byList !== null) return byList ? 'ko' : 'en';
  const tz = String(clues.timeZone ?? '').trim().toLowerCase();
  if (tz) return KOREAN_TIME_ZONES.includes(tz) ? 'ko' : 'en';
  return 'ko';
}

export function deviceClues(): { locale: string; languages: string[]; timeZone: string } {
  let locale = '', timeZone = '';
  try {
    const o = Intl.DateTimeFormat().resolvedOptions();
    locale = o.locale ?? '';
    timeZone = o.timeZone ?? '';
  } catch { }
  const nav = typeof navigator !== 'undefined' ? (navigator as { language?: unknown; languages?: unknown }) : {};
  if (!locale && typeof nav.language === 'string') locale = nav.language;
  const languages = Array.isArray(nav.languages) ? nav.languages.filter((l): l is string => typeof l === 'string') : [];
  return { locale, languages, timeZone };
}

const DEFAULT_LANG: Lang = pickLang(deviceClues());
const NO_STORAGE ={ getItem: async () => null, setItem: async () => {}, removeItem: async () => {} };

type LangState = {
  lang: Lang;
  setLang: (l: Lang) => void;
  toggle: () => void;
};

export const useLang = create<LangState>()(
  persist(
    (set, get) => ({
      lang: QUERY_LANG ?? DEFAULT_LANG,
      setLang: (lang) => set({ lang }),
      toggle: () => set({ lang: get().lang === 'ko' ? 'en' : 'ko' }),
    }),
    {
      name: 'rbq-lang',
      storage: createJSONStorage(() => (QUERY_LANG ? NO_STORAGE : AsyncStorage)),
      onRehydrateStorage: () => (s) => { if (s?.lang) _lang = s.lang; },
    },
  ),
);

let _lang: Lang = QUERY_LANG ?? DEFAULT_LANG;
export function getLang(): Lang { return _lang; }
useLang.subscribe((s) => { _lang = s.lang; });

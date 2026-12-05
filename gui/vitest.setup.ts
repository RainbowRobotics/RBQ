import { createJSONStorage } from 'zustand/middleware';
import { useLang } from '@/store/lang';

useLang.persist.setOptions({ storage: createJSONStorage(() => ({ getItem: () => null, setItem: () => {}, removeItem: () => {} })) });
useLang.setState({ lang: 'ko' });

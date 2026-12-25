import { vi } from 'vitest';
import { createJSONStorage } from 'zustand/middleware';
import { useLang } from '@/store/lang';

vi.mock('@react-native-async-storage/async-storage', () => ({
  default: { getItem: async () => null, setItem: async () => {}, removeItem: async () => {} },
}));

useLang.persist.setOptions({ storage: createJSONStorage(() => ({ getItem: () => null, setItem: () => {}, removeItem: () => {} })) });
useLang.setState({ lang: 'ko' });

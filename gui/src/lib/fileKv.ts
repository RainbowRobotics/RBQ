import AsyncStorage from '@react-native-async-storage/async-storage';
import type { StateStorage } from 'zustand/middleware';
import { isDesktop } from '@/lib/desktopBridge';

const kvUrl = (name: string) => `/kv?key=${encodeURIComponent(name)}`;
const latest = new Map<string, string>();
const writing = new Set<string>();

async function putFile(name: string, value: string): Promise<void> {
  latest.set(name, value);
  if (writing.has(name)) return;
  writing.add(name);
  try {
    while (latest.has(name)) {
      const v = latest.get(name)!;
      latest.delete(name);
      try { await fetch(kvUrl(name), { method: 'PUT', body: v }); } catch { }
    }
  } finally { writing.delete(name); }
}

export const fileBackedStorage: StateStorage = {
  getItem: async (name) => {
    let absent = false;
    if (isDesktop()) {
      try {
        const r = await fetch(kvUrl(name));
        if (r.ok) { const v = await r.text(); if (v) return v; }
        absent = r.status === 404;
      } catch { }
    }
    const v = await AsyncStorage.getItem(name);
    if (absent && v) void putFile(name, v);
    return v;
  },
  setItem: async (name, value) => {
    await AsyncStorage.setItem(name, value);
    if (isDesktop()) void putFile(name, value);
  },
  removeItem: async (name) => {
    await AsyncStorage.removeItem(name);
    if (isDesktop()) void putFile(name, '');
  },
};

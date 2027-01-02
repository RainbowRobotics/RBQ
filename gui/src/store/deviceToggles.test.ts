import { describe, it, expect, vi } from 'vitest';

const mem = new Map<string, string>();
vi.mock('@react-native-async-storage/async-storage', () => ({
  default: {
    getItem: async (k: string) => mem.get(k) ?? null,
    setItem: async (k: string, v: string) => { mem.set(k, v); },
    removeItem: async (k: string) => { mem.delete(k); },
  },
}));

import { useRobotSettings } from './robotSettings';
import { useDeviceToggles } from './deviceToggles';
import { addPreset } from '@/lib/ptzPanel';

describe('PTZ presets — per robot serial', () => {
  it('each robot keeps its own presets; an unknown robot starts empty', () => {
    useRobotSettings.setState({ serial: '', bySerial: {} });
    useRobotSettings.getState().setSerial('RBQ-A');
    const a = addPreset([], { pan: 0.4, tilt: -0.1, zoom: 8 })!;
    useDeviceToggles.setState({ ptzPresets: a });
    expect(useRobotSettings.getState().bySerial['RBQ-A']['device.ptzPresets']).toEqual(a);

    useRobotSettings.getState().setSerial('RBQ-B');
    expect(useDeviceToggles.getState().ptzPresets).toEqual([]);

    useRobotSettings.getState().setSerial('RBQ-A');
    expect(useDeviceToggles.getState().ptzPresets).toEqual(a);
  });
});

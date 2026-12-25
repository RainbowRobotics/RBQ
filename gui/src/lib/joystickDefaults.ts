import { nextKeymap } from '@/lib/accessKeymap';

export const JOY_DEFAULTS = {
  sensitivity: 62, deadzone: 22,
  gpUiMode: 'auto' as 'auto' | 'virtual' | 'gamepad',
  gpSensitivity: 62, gpDeadzone: 15,
  gpAllButtons: false, gpOneStick: false, gpCruise: false, gpPublishHz: 40,
};
export type JoySettings = typeof JOY_DEFAULTS;

export const joyDefaults = (level: 1 | 2 | 3 | 4): JoySettings =>
  ({ ...JOY_DEFAULTS, gpAllButtons: nextKeymap(1, level, JOY_DEFAULTS.gpAllButtons) });

export const isJoyDefault = (s: JoySettings, level: 1 | 2 | 3 | 4): boolean => {
  const d = joyDefaults(level);
  return (Object.keys(d) as (keyof JoySettings)[]).every((k) => s[k] === d[k]);
};

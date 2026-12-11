import { robotKinds } from '@/modules/registry';

export type BackInput = 'hw' | 'esc' | 'pad';
export type BackAction = 'pop' | 'hub' | 'quit' | null;

const TOP = ['/hub'];
const ARM = ['/arm', '/arm-door', '/arm-manual', '/arm-motion'];
const FRONT_FOOT = '/front-foot';

export const padDrivesRoute = (path: string) => ARM.includes(path) || robotKinds.some((k) => k.route === path);
const PAD_INPUT = ['/', '/gamepad', ...ARM, FRONT_FOOT];

export const padIsInput = (path: string) => PAD_INPUT.includes(path) || robotKinds.some((k) => k.route === path);

export function backAction(input: BackInput, path: string, canGoBack: boolean, canQuit: boolean, standalone = false): BackAction {
  if (input === 'pad' && padIsInput(path)) return null;
  if (input === 'esc' && (ARM.includes(path) || path === FRONT_FOOT)) return null;
  if (canGoBack) return 'pop';
  if (standalone) return null;
  if (!TOP.includes(path)) return 'hub';
  return canQuit ? 'quit' : null;
}

import { AppState } from 'react-native';
import { activateKeepAwakeAsync, deactivateKeepAwake } from 'expo-keep-awake';

let job: Promise<void> = Promise.resolve();
const run = (op: () => Promise<void>) => { job = job.then(op).catch(() => {}); };

export function keepAwake(): () => void {
  const on = () => run(() => activateKeepAwakeAsync());
  on();
  const sub = AppState.addEventListener('change', (st) => { if (st === 'active') on(); });
  return () => { sub.remove(); run(() => deactivateKeepAwake()); };
}

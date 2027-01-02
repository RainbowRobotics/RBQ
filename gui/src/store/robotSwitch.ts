import { SIM_SERIAL, useRobots } from './robots';

let last = useRobots.getState().currentSerial;
let seq = 0;
const subs: (() => void)[] = [];
useRobots.subscribe(({ currentSerial: cur }) => {
  if (cur === last || cur === SIM_SERIAL) return;
  const same = !last || last === SIM_SERIAL || (last.startsWith('pending:') && !cur?.startsWith('pending:'));
  last = cur;
  if (same) return;
  seq++;
  subs.forEach((f) => f());
});

export const onRobotSwitch = (f: () => void) => { subs.push(f); };
export const robotSeq = () => seq;

import { rest } from './rest';
import type { CommandOptions } from './commandBus';
import { askStandGate, standBlockOf } from './standGate';

export function sendUserCommand(
  target: number, cmd: number,
  paraInt: number[] = [], paraChar: number[] = [], paraFloat: number[] = [],
  options?: CommandOptions, force = false,
): Promise<unknown> {
  const sent: Promise<unknown> = rest.commandStruct('', target, cmd, {
    ...(paraInt.length ? { int: paraInt } : null),
    ...(paraChar.length ? { char: paraChar } : null),
    ...(paraFloat.length ? { float: paraFloat } : null),
    ...(force ? { force: true } : null),
  }, options).catch((e) => {
    if (options?.signal?.aborted) return;
    if (!force && standBlockOf(e)) return new Promise((again) => {
      askStandGate(e, () => again(sendUserCommand(target, cmd, paraInt, paraChar, paraFloat, options, true)));
    });
    console.warn(`[cmd] USER_COMMAND target=${target} cmd=${cmd} 실패:`, (e as any)?.message ?? e);
    throw e;
  });
  sent.catch(() => {});
  return sent;
}

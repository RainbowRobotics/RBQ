import * as React from 'react';

const internals = (React as any).__CLIENT_INTERNALS_DO_NOT_USE_OR_WARN_USERS_THEY_CANNOT_UPGRADE as { H: unknown };
type Slot = { v?: unknown; deps?: unknown[]; cleanup?: (() => void) | void };
type Inst = { slots: Slot[]; at: number; effects: (() => void)[]; dirty: boolean };
let cur: Inst | null = null;

const slot = (make: () => Slot): Slot => {
  const c = cur!;
  return (c.slots[c.at++] ??= make());
};
const same = (a?: unknown[], b?: unknown[]) => !!a && !!b && a.length === b.length && a.every((x, i) => Object.is(x, b[i]));

function useState(init?: unknown) {
  const c = cur!;
  const s = slot(() => ({ v: typeof init === 'function' ? init() : init }));
  return [s.v, (n: unknown) => {
    const v = typeof n === 'function' ? n(s.v) : n;
    if (!Object.is(v, s.v)) { s.v = v; c.dirty = true; }
  }];
}
function useMemo(make: () => unknown, deps?: unknown[]) {
  const s = slot(() => ({}));
  if (!same(s.deps, deps)) { s.v = make(); s.deps = deps; }
  return s.v;
}
function useEffect(fn: () => (() => void) | void, deps?: unknown[]) {
  const s = slot(() => ({}));
  if (same(s.deps, deps)) return;
  s.deps = deps;
  cur!.effects.push(() => { if (s.cleanup) s.cleanup(); s.cleanup = fn(); });
}
const hooks = {
  useState, useMemo, useEffect, useLayoutEffect: useEffect,
  useCallback: (fn: unknown, deps?: unknown[]) => useMemo(() => fn, deps),
  useRef: (init?: unknown) => slot(() => ({ v: { current: init } })).v,
  useContext: () => undefined,
  useDebugValue: () => {},
  useSyncExternalStore: (_sub: unknown, get: () => unknown) => get(),
};

export function mount(render: () => unknown) {
  const inst: Inst = { slots: [], at: 0, effects: [], dirty: true };
  const m = {
    tree: undefined as unknown,
    update() {
      do {
        inst.dirty = false; inst.at = 0; cur = inst;
        const h = internals.H; internals.H = hooks;
        try { m.tree = render(); } finally { cur = null; internals.H = h; }
        for (const run of inst.effects.splice(0)) run();
      } while (inst.dirty);
    },
    unmount() { for (const s of inst.slots) if (s.cleanup) s.cleanup(); },
  };
  m.update();
  return m;
}

type El = { type?: unknown; props: Record<string, any> };
export const text = (n: unknown): string =>
  Array.isArray(n) ? n.map(text).join('') : typeof n === 'string' || typeof n === 'number' ? String(n) : (n as El)?.props ? text((n as El).props.children) : '';
export function findAll(n: unknown, pred: (e: El) => boolean): El[] {
  if (Array.isArray(n)) return n.flatMap((x) => findAll(x, pred));
  const e = n as El;
  if (!e?.props) return [];
  return [...(pred(e) ? [e] : []), ...findAll(e.props.children, pred)];
}
export const button = (tree: unknown, label: string) => {
  const b = findAll(tree, (e) => !!e.props.onPress && (e.props.label === label || text(e) === label)).pop();
  if (!b) throw new Error(`버튼 '${label}' 이 없다`);
  return b;
};
export const press = (tree: unknown, label: string) => {
  const b = button(tree, label);
  if (b.props.disabled) throw new Error(`버튼 '${label}' 이 막혀 있다`);
  return b.props.onPress();
};
export const flush = () => new Promise((r) => setTimeout(r, 0));

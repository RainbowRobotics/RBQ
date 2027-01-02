import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { createElement, type ReactNode } from 'react';
// @ts-expect-error
import { renderToStaticMarkup } from 'react-dom/server';

type Btn = { onPress?: () => void; onPressIn?: () => void; onPressOut?: () => void; children?: ReactNode };
const ui = vi.hoisted(() => ({ btn: [] as Btn[], sent: [] as number[][], refs: [] as { current: unknown }[], at: 0, fx: [] as (() => void | (() => void))[], app: [] as ((s: string) => void)[] }));
vi.mock('react', async (load) => ({
  ...(await load<typeof import('react')>()),
  useRef: (v: unknown) => (ui.refs[ui.at++] ??= { current: v }),
  useEffect: (f: () => void) => { ui.fx.push(f); },
}));
const box = vi.hoisted(() => ({ children }: { children?: ReactNode }) => children ?? null);
const none = vi.hoisted(() => () => null);
vi.mock('react-native', async () => {
  const react = await import('react');
  return { AppState: { addEventListener: (_: string, f: (s: string) => void) => { ui.app.push(f); return { remove: () => {} }; } }, Platform: { OS: 'android' }, View: box, Text: box, StyleSheet: { create: (s: unknown) => s }, Pressable: (p: Btn) => react.createElement('b', { id: String(ui.btn.push(p) - 1) }, p.children) };
});
vi.mock('@/theme', () => ({ useTheme: () => ({ c: {}, radius: {}, fonts: {} }) }));
vi.mock('@/components/anim', () => ({ Tappable: none }));
vi.mock('@/components/Icon', () => ({ Icon: none }));
vi.mock('@/components/RobotModel3D', () => ({ RobotModel3D: none }));
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/lib/userCommand', () => ({ sendUserCommand: async (_p: number, _c: number, args: number[] = []) => { ui.sent.push(args); } }));
const telemetry = vi.hoisted(() => ({ motionConn: 'connected', robot: { joints: Array.from({ length: 12 }, (_, i) => ({ locked: true, position: (i * Math.PI) / 180 })) } }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: (f: (s: unknown) => unknown) => f(telemetry) }));

import { RecoveryPanel } from './RecoveryPanel';
import { LEGS } from '@/lib/robotPose';

const TITLE = { FL: 'FL · 앞왼쪽', FR: 'FR · 앞오른쪽', RL: 'RL · 뒤왼쪽', RR: 'RR · 뒤오른쪽' };

describe('수동 복구 패널의 다리 카드', () => {
  beforeEach(() => { ui.btn = []; ui.sent = []; ui.refs = []; ui.at = 0; ui.fx = []; ui.app = []; });
  afterEach(() => { vi.useRealTimers(); telemetry.robot.joints[9].locked = true; });

  it.each(LEGS.map((l) => [l.name, l.base] as const))('%s 카드는 그 다리의 관절(%i 번부터 셋)이다', (leg, base) => {
    const html: string = renderToStaticMarkup(createElement(RecoveryPanel));
    const from = html.indexOf(TITLE[leg]);
    expect(from).toBeGreaterThan(0);
    const next = Math.min(html.length, ...Object.values(TITLE).map((x) => html.indexOf(x)).filter((i) => i > from));
    const cells = [...html.slice(from, next).matchAll(/<b id="(\d+)">(J\d+ \S+) .*?([\d.]+)°<b id="\d+">−<\/b><b id="(\d+)">\+<\/b>/g)];
    expect(cells.map((c) => [c[2], c[3]])).toEqual(['Roll', 'Hip', 'Knee'].map((nm, i) => [`J${base + i} ${nm}`, `${base + i}.0`]));

    for (const [, cell, , , plus] of cells) {
      ui.btn[+cell].onPress!();
      ui.btn[+plus].onPressIn!(); ui.btn[+plus].onPressOut!();
    }
    expect(ui.sent).toEqual([0, 1, 2].flatMap((i) => [[base + i, 0], [base + i, 1, 1], [base + i, 0, 0]]));
  });

  const draw = () => { ui.btn = []; ui.at = 0; ui.fx = []; const html: string = renderToStaticMarkup(createElement(RecoveryPanel)); ui.fx.forEach((f) => f()); return html; };
  const plusOf9 = (html: string) => ui.btn[+/J9 Roll .*?<b id="\d+">−<\/b><b id="(\d+)">/.exec(html)![1]];

  it('누른 채 관절이 풀리면(onPressOut 이 안 온다) 조그를 멈춘다 — 다시 잠가도 저절로 안 움직인다', () => {
    vi.useFakeTimers();
    plusOf9(draw()).onPressIn!();
    telemetry.robot.joints[9].locked = false; draw();
    expect(ui.sent).toEqual([[9, 1, 1], [9, 0, 0]]);
    vi.advanceTimersByTime(2000);
    expect(ui.sent).toHaveLength(2);
  });

  it('누른 채 앱이 뒤로 가면 조그를 멈춘다', () => {
    vi.useFakeTimers();
    plusOf9(draw()).onPressIn!();
    ui.app.forEach((f) => f('background'));
    vi.advanceTimersByTime(2000);
    expect(ui.sent).toEqual([[9, 1, 1], [9, 0, 0]]);
  });
});

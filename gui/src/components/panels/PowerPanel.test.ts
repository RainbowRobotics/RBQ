import { beforeEach, describe, expect, it, vi } from 'vitest';
import { button, findAll, flush, mount, press } from '@/testing/miniReact';

const h = vi.hoisted(() => ({
  stub: (...names: string[]) => Object.fromEntries(names.map((n) => [n, n])), color: new Proxy({}, { get: () => '#101010' }),
  gait: 'SITTING', standing: false as boolean | undefined, legs: true,
  sent: [] as unknown[], told: [] as string[], poll: () => {},
  refuse: '', tone: '' as string | undefined,
}));
const robot = () => ({ ip: 'robot', gait: h.gait });
const tele = () => ({ pdu: { fetLeg: h.legs, fetAdd: true, visionPc: true, lidar: true, comm: true, amp: true }, robot: h.standing === undefined ? undefined : { isStanding: h.standing } });
vi.mock('react-native', () => ({ ...h.stub('View', 'Text'), StyleSheet: { create: (s: unknown) => s } }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: h.color, fonts: {}, radius: {} }) }));
vi.mock('@/components/Icon', () => h.stub('Icon'));
vi.mock('@/components/anim', () => h.stub('Tappable'));
vi.mock('@/components/ui/controls', () => ({ Toggle: 'Toggle', ToggleName: { Provider: 'ToggleName' } }));
vi.mock('@/components/ui/ConfirmModal', () => h.stub('ConfirmModal'));
vi.mock('@/components/ui/overlays', () => h.stub('Modal'));
vi.mock('@/components/panels/settings/common', () => ({ ...h.stub('H2', 'Desc', 'Group'), useLegible: () => false }));
vi.mock('@/components/panels/LedBottomGroup', () => h.stub('LedBottomGroup'));
vi.mock('@/components/panels/FdPortPanelArt', () => h.stub('FdPortPanelArt'));
vi.mock('@/components/panels/V2PortPanelArt', () => h.stub('V2PortPanelArt'));
vi.mock('@/components/panels/VisionResetRow', () => h.stub('VisionResetRow'));
vi.mock('@/components/CalibFixButton', () => h.stub('CalibFixButton'));
vi.mock('@/lib/commissioning', () => h.stub('calibAllowed'));
vi.mock('@/lib/useFocusedInterval', () => ({ useFocusedInterval: (cb: () => void) => { h.poll = cb; } }));
vi.mock('@/components/DoneToast', () => ({ notify: (m: string, tone?: string) => { h.told.push(m); h.tone = tone; } }));
vi.mock('@/lib/rest', () => ({ actions: {
  pduFd: async () => ({ pdu_fd: { port_out: Array.from({ length: 19 }, (_, index) => ({ index, state: h.legs ? 1 : 0, voltage: 53, current: 0 })) } }),
  pduFdPort: async (...a: unknown[]) => { h.sent.push(a); if (h.refuse) throw new Error(h.refuse); },
  pduPower: async (...a: unknown[]) => { h.sent.push(a); if (h.refuse) throw new Error(h.refuse); },
} }));
vi.mock('@/store/capability', () => ({ useFeatureCanFd: () => false, useFeatureBottomLed: () => false }));
vi.mock('@/store/robot', () => ({ useRobot: Object.assign((f: (s: unknown) => unknown) => f(robot()), { getState: () => robot() }) }));
vi.mock('@/store/telemetry', () => ({ useTelemetry: Object.assign((f: (s: unknown) => unknown) => f(tele()), { getState: () => tele() }) }));

import { PowerPanel, type ConfirmReq } from './PowerPanel';
import { FdPowerRails } from './FdPowerPanel';
import { changePower } from '@/components/PowerRowSwitch';
import { FD_PORT } from '@/lib/pduFd';
import { PDU_PORT } from '@/lib/robotState';

type Any = any;
beforeEach(() => { h.gait = 'SITTING'; h.standing = false; h.legs = true; h.sent = []; h.told = []; h.refuse = ''; });

describe.each([
  ['옛 전원 보드', () => PowerPanel(), PDU_PORT.LEG_48V],
  ['버전 3(CAN-FD)', () => FdPowerRails(), FD_PORT.LEG_48V],
])('정비 › 전원의 LEGS — %s', (_name, panel, port) => {
  const open = async () => {
    const m = mount(panel);
    h.poll(); await flush(); m.update();
    const row = () => {
      const e = findAll(m.tree, (x) => x.props.nm === 'LEGS')[0] as Any;
      return (mount(() => e.type(e.props)).tree as Any).props as { sub: string; right: unknown };
    };
    return {
      row, update: () => m.update(),
      off: () => button(row().right, '끄기').props.disabled as boolean,
      tap: (label: string) => { press(row().right, label); m.update(); },
      confirm: () => { findAll(m.tree, (e) => e.type === 'ConfirmModal')[0].props.onConfirm(); m.update(); },
    };
  };

  it('[앉기]를 눌러 이름이 SITTING 이어도 아직 서 있는 높이면 막고 이유를 보인다 — 다 앉으면 풀린다', async () => {
    h.standing = true;
    const p = await open();
    expect(p.off()).toBe(true);
    expect(p.row().sub).toContain('아직 서 있음');
    h.standing = false; p.update();
    expect(p.off()).toBe(false);
  });
  it('비상정지로 내려앉는 중에도 막는다', async () => {
    h.gait = 'FALL_MODE'; h.standing = true;
    expect((await open()).off()).toBe(true);
  });
  it('서 있거나 걷는 이름이면 막고 그 이름을 보인다', async () => {
    h.gait = 'TROTTING'; h.standing = true;
    const p = await open();
    expect(p.off()).toBe(true);
    expect(p.row().sub).toContain('TROTTING');
  });
  it.each(['SITTING', 'CONTROL_OFF', 'FALL_MODE'])('다 앉은 %s 는 확인을 거쳐 끈다', async (gait) => {
    h.gait = gait;
    const p = await open();
    p.tap('끄기');
    expect(h.sent).toEqual([]);
    p.confirm();
    expect(h.sent).toEqual([['robot', port, false]]);
    expect(h.told).toEqual([]);
  });
  it('확인창이 떠 있는 동안 일어섰으면 보내지 않고 이유를 알린다', async () => {
    const p = await open();
    p.tap('끄기');
    h.standing = true;
    p.confirm();
    expect(h.sent).toEqual([]);
    expect(h.told).toHaveLength(1);
  });
  it('상태 프레임이 안 오는 로봇은 이름으로만 정한다', async () => {
    h.standing = undefined;
    expect((await open()).off()).toBe(false);
    h.gait = 'STANDING';
    expect((await open()).off()).toBe(true);
  });
  it('켜기는 서 있어도 확인만 거친다', async () => {
    h.legs = false; h.gait = 'STANDING'; h.standing = true;
    const p = await open();
    p.tap('켜기'); p.confirm();
    expect(h.sent).toEqual([['robot', port, true]]);
  });
});

describe.each([
  ['옛 전원 보드', () => PowerPanel(), ['LEGS', 'ARM · ADDON', '12V U-PC', '12V 포트 1', '12V AMP']],
  ['버전 3(CAN-FD)', () => FdPowerRails(), ['LEGS', 'PWR-CAN', '카메라 0 (하부 · 전방 보드)', '12V/LAN 0', '12V AMP']],
])('정비 › 전원 — %s: 로봇이 거절하면 까닭을 알린다', (_name, panel, rows) => {
  it.each(rows)('%s 끄기', async (nm) => {
    h.refuse = '/api/pdu → 409 (robot is standing)';
    const m = mount(panel);
    h.poll(); await flush(); m.update();
    const row = findAll(m.tree, (e) => e.props.nm === nm)[0] as Any;
    if (row.props.right) row.props.right.props.onChange(false);
    else press((mount(() => row.type(row.props)).tree as Any).props.right, '끄기');
    m.update();
    findAll(m.tree, (e) => e.type === 'ConfirmModal')[0]?.props.onConfirm();
    await flush();
    expect(h.sent).toHaveLength(1);
    expect(h.told).toEqual([`${nm} — robot is standing`]);
    expect(h.tone).toBe('warn');
  });
});

describe('상단 12V 포트 끄기 — 모두 확인하고, 통신 모듈이 물린 포트 4 는 연결이 불가하다고 알린다', () => {
  const byRow = (m: Any, nm: string) => (findAll(m.tree, (e) => e.props.nm === nm)[0] as Any).props.right.props.onChange(false);
  const byArt = (m: Any, port: number) => (findAll(m.tree, (e) => e.type === 'V2PortPanelArt')[0] as Any).props.onPress(port);
  const COMM_MSG = '통신 모듈 포트를 끄면 로봇 연결이 불가합니다';
  const ANY_MSG = '통신장비가 연결되어 있다면 앱과의 연결이 끊길 수 있습니다';
  it.each([
    ['목록의 포트 4', (m: Any) => byRow(m, '12V 포트 4'), PDU_PORT.COMM, COMM_MSG],
    ['그림의 포트 4', (m: Any) => byArt(m, PDU_PORT.COMM), PDU_PORT.COMM, COMM_MSG],
    ['목록의 포트 1', (m: Any) => byRow(m, '12V 포트 1'), PDU_PORT.LIDAR, ANY_MSG],
    ['그림의 포트 1', (m: Any) => byArt(m, PDU_PORT.LIDAR), PDU_PORT.LIDAR, ANY_MSG],
  ])('%s', async (_name, off, port, msg) => {
    const m = mount(() => PowerPanel());
    off(m); m.update();
    expect(h.sent).toEqual([]);
    const ask = findAll(m.tree, (e) => e.type === 'ConfirmModal')[0] as Any;
    expect(ask.props.message).toContain(msg);
    ask.props.onConfirm();
    await flush();
    expect(h.sent).toEqual([['robot', port, false]]);
  });
});

describe('대시보드 전원 표의 LEGS 스위치', () => {
  const flip = (next: boolean) => {
    const asked: ConfirmReq[] = [];
    changePower({ nm: 'LEGS', sub: '', on: !next, ask: 'always', legGuard: true, fire: async (on) => { h.sent.push(on); } }, next, (r) => { asked.push(r); });
    return asked;
  };

  it('이름이 SITTING 이어도 아직 서 있는 높이면 확인창도 없이 이유를 알린다', () => {
    h.standing = true;
    expect(flip(false)).toEqual([]);
    expect(h.told.join()).toContain('아직 서 있음');
  });
  it('확인창이 떠 있는 동안 일어섰으면 보내지 않는다', () => {
    const [ask] = flip(false);
    h.standing = true;
    ask.run();
    expect(h.sent).toEqual([]);
    expect(h.told).toHaveLength(1);
  });
  it('다 앉았으면 끄고, 켜기는 서 있어도 보낸다', () => {
    flip(false)[0].run();
    h.gait = 'STANDING'; h.standing = true;
    flip(true)[0].run();
    expect(h.sent).toEqual([false, true]);
    expect(h.told).toEqual([]);
  });
});

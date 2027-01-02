import { describe, expect, it } from 'vitest';
import { backAction, padDrivesRoute, padIsInput } from './backNav';
import { robotKinds, type RobotKind } from '@/modules/registry';

robotKinds.push({ key: 'kind-x', route: '/kind-x' } as RobotKind);

describe('backAction', () => {
  it('돌아갈 화면이 있으면 pop', () => {
    expect(backAction('hw', '/settings', true, true)).toBe('pop');
    expect(backAction('esc', '/log', true, true)).toBe('pop');
  });
  it('최상위 컨트롤은 허브로 — 앱을 닫지 않는다', () => {
    expect(backAction('hw', '/', false, true)).toBe('hub');
    expect(backAction('esc', '/kind-x', false, true)).toBe('hub');
  });
  it('허브는 종료 확인, 종료할 수 없는 브라우저는 아무것도 안 함 — 로그인 화면은 허브에서 들어가는 하위 화면', () => {
    expect(backAction('hw', '/hub', false, true)).toBe('quit');
    expect(backAction('pad', '/login', false, true)).not.toBe('quit');
    expect(backAction('esc', '/hub', false, false)).toBe(null);
  });
  it('패드 B 는 조종·팔·진단 화면에서 안 먹는다 — 팔 수동은 떠나는 순간 팔을 접어서 패드 B 하나로 팔이 움직인다', () => {
    for (const p of ['/', '/kind-x', '/gamepad', '/arm-manual', '/arm']) expect(backAction('pad', p, true, true)).toBe(null);
    expect(backAction('pad', '/settings', true, true)).toBe('pop');
  });
  it('패드가 로봇에 나가는 경로 — 로봇 종류의 조종 화면과 팔 화면(팔 조작 모드에서 스틱이 팔 끝을 움직인다)', () => {
    for (const p of ['/kind-x', '/arm', '/arm-door', '/arm-manual', '/arm-motion']) expect(padDrivesRoute(p)).toBe(true);
    for (const p of ['/hub', '/settings', '/dashboard', '/gamepad', '/']) expect(padDrivesRoute(p)).toBe(false);
  });
  it('앞발 화면은 패드 B와 Esc로 떠나지 않고 하드웨어 뒤로는 허용한다', () => {
    expect(padIsInput('/front-foot')).toBe(true);
    expect(backAction('pad', '/front-foot', true, true)).toBe(null);
    expect(backAction('esc', '/front-foot', true, true)).toBe(null);
    expect(backAction('hw', '/front-foot', true, true)).toBe('pop');
    expect(backAction('hw', '/front-foot', false, true)).toBe('hub');
  });
  it('단독 페이지(웹으로 바로 연 모듈 화면)는 돌아갈 곳이 없으면 아무것도 안 함', () => {
    expect(backAction('esc', '/x', false, true, true)).toBe(null);
    expect(backAction('esc', '/x', true, true, true)).toBe('pop');
  });
  it('Esc 는 팔 화면에서 안 먹는다(조그 멈춤), 하드웨어 뒤로는 먹는다(접기 경로)', () => {
    expect(backAction('esc', '/arm-manual', false, true)).toBe(null);
    expect(backAction('hw', '/arm-manual', false, true)).toBe('hub');
  });
});

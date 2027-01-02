import { expect, it, vi } from 'vitest';
vi.mock('./auth', () => ({ robotAuth: () => ({}), reportAuthFailure: () => {} }));
vi.mock('./endpoints', () => ({ restBase: () => '', streamerBase: () => '' }));
vi.mock('@/lib/demoFlag', () => ({ isDemo: () => false, demoDriver: () => undefined }));
const dcCommand = vi.hoisted(() => vi.fn(async (_method: string, _path: string, _body: object) => ({})));
vi.mock('./commandBus', () => ({ dcCommand, streamerCommand: vi.fn() }));
vi.mock('./robotTunnel', () => ({ RemoteUnsupportedError: class extends Error {}, tunnelFetch: vi.fn(), tunnelReady: () => true, viaRemote: () => false }));
import { actions } from './rest';

it('주행 값은 바꾼 칸만 싣고, 셋을 다 요구하는 옛 로봇엔 화면 값 셋을 다 싣는다', async () => {
  const walk = { max_speed: 50, body_height: 0 };
  await actions.setBodyTilt('', 5, walk, ['body_height']);
  await actions.setBodyTilt('', 5, walk, ['body_tilt']);
  await actions.setBodyTilt('', 5, walk);
  expect(dcCommand.mock.calls.map((c) => c[2])).toEqual([
    { unit: 'si', body_height: -0.25 },
    { unit: 'si', body_tilt: 5 },
    { unit: 'si', max_speed: 1.5, body_height: -0.25, body_tilt: 5 },
  ]);
});

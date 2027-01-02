import { afterEach, describe, expect, it, vi } from 'vitest';
vi.mock('react-native', () => ({ Platform: { OS: 'web' } }));
vi.mock('./endpoints', () => ({ restBase: () => '', streamerBase: () => '' }));
import { useLang } from '@/store/lang';
import { commandRefused } from './commandBus';
import { HttpError, RemoteUnsupportedError, restErrorText } from './rest';

const PATH = '/api/vision/heightmap/settings';
const refused = (status: number, body: { error?: string; reason?: string }) =>
  new HttpError(status, `/api/motion/command → ${status} (${body.reason || body.error})`, JSON.stringify(body));

describe('restErrorText', () => {
  afterEach(() => useLang.setState({ lang: 'ko' }));

  it('영상 프로그램의 거절 — 까닭만', () => {
    const e = commandRefused(PATH, 503, { error: 'heightmap is not running' });
    expect(restErrorText(e)).toBe('계단 맵이 돌고 있지 않습니다');
    expect(e.message).toBe(`${PATH} → command status 503 (heightmap is not running)`);
  });

  it('로봇의 거절 — 짧은 갈래(reason)보다 문장(error)을 쓴다', () => {
    expect(restErrorText(refused(409, { error: 'an SDK program is controlling the legs', reason: 'legs held' }))).toBe('외부 프로그램(SDK·RLWalk)이 다리를 움직이고 있습니다');
    expect(restErrorText(refused(409, { error: 'robot is not sitting', reason: 'standing' }))).toBe('로봇이 앉아 있지 않습니다 — 앉힌 뒤 다시 하세요');
    expect(restErrorText(new Error('/api/trip/reset → 403 (not owner)'))).toBe('제어권이 없습니다 — 상단바에서 제어권을 가져오세요');
  });

  it('SLAM 의 거절은 까닭이 글로만 온다', () => {
    expect(restErrorText('no path to the goal from here')).toBe('여기서 목표까지 이어진 길이 없습니다');
    expect(restErrorText('status 500')).toBe('로봇이 처리하지 못했습니다 (HTTP 500)');
  });

  it('표에 없으면 로봇의 영어 그대로, 괄호가 들어 있어도 자르지 않는다', () => {
    expect(restErrorText(commandRefused('/api/x', 400, { error: 'leg out of range (0..3)' }))).toBe('leg out of range (0..3)');
    expect(restErrorText(new Error('/api/x → 400 (leg out of range (0..3))'))).toBe('leg out of range (0..3)');
  });

  it('까닭이 없을 때만 번호를 남긴다', () => {
    expect(restErrorText(commandRefused('/api/x', 500))).toBe('로봇이 처리하지 못했습니다 (HTTP 500)');
    expect(restErrorText(new HttpError(502, '/api/logs → HTTP 502', '<html>'))).toBe('로봇이 처리하지 못했습니다 (HTTP 502)');
    expect(restErrorText(new HttpError(404, '/api/log?f=a → HTTP 404', '{"error":"no file: a"}'))).toBe('no file: a');
  });

  it('답이 없거나 연결 전이면 그렇게 말한다', () => {
    expect(restErrorText(new HttpError(0, '/api/x — command 응답 없음(8s)'))).toBe('로봇이 응답하지 않습니다');
    expect(restErrorText(new HttpError(0, '/api/x — 응답 없음(10s)'))).toBe('로봇이 응답하지 않습니다');
    expect(restErrorText(new Error('/api/x — 스트리머 연결 전(command 채널 미등록)'))).toBe('연결이 없어 보내지 않았습니다');
    expect(restErrorText(new HttpError(0, '/api/x — 연결이 없어 보내지 않았습니다'))).toBe('연결이 없어 보내지 않았습니다');
    expect(restErrorText(new RemoteUnsupportedError('/api/x'))).toMatch(/^이 로봇 소프트웨어는 원격에서/);
  });

  it('앱이 만든 글은 그대로다', () => {
    expect(restErrorText(new Error('파일이 너무 큽니다(130MB)'))).toBe('파일이 너무 큽니다(130MB)');
    expect(restErrorText('그냥 글')).toBe('그냥 글');
  });

  it('영어 화면 — 로봇의 영어 그대로, 앱의 글은 영어로', () => {
    useLang.setState({ lang: 'en' });
    expect(restErrorText(commandRefused(PATH, 503, { error: 'heightmap is not running' }))).toBe('heightmap is not running');
    for (const e of [commandRefused('/api/x', 500), new HttpError(0, '/api/x — 응답 없음(10s)'), new Error('/api/x — 연결 전(command 채널 미등록)'), new RemoteUnsupportedError('/api/x')])
      expect(restErrorText(e)).not.toMatch(/[가-힣]|\/api/);
  });
});

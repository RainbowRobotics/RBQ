import { describe, it, expect, vi } from 'vitest';

vi.mock('@/lib/demoFlag', () => ({ getDemoBaseRobot: () => null }));
vi.mock('@react-native-async-storage/async-storage', () => ({
  default: { getItem: vi.fn(async () => null), setItem: vi.fn(async () => {}), removeItem: vi.fn(async () => {}) },
}));

import { reportAuthFailure } from '@/lib/auth';
import { useRobot } from './robot';

describe('로봇 목록이 없는 앱의 401', () => {
  it('연결하다 거절되면 까닭이 남는다', () => {
    useRobot.setState({ conn: 'connecting', connError: null, authNeeded: false });
    reportAuthFailure();
    expect(useRobot.getState().connError).toMatch(/비밀번호가 맞지 않습니다/);
    expect(useRobot.getState().authNeeded).toBe(true);
  });
  it('붙어 있는 동안의 요청이나 주소 확인의 401 은 연결 실패로 적지 않는다', () => {
    useRobot.setState({ conn: 'connected', connError: null, authNeeded: false });
    reportAuthFailure();
    useRobot.setState({ conn: 'disconnected' });
    reportAuthFailure('192.168.0.10', true);
    expect(useRobot.getState().connError).toBeNull();
  });
});

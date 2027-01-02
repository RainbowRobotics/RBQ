import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';

vi.mock('@/store/robot', async () => {
  const { create } = await import('zustand');
  return { useRobot: create(() => ({ robot: null })) };
});

import { useRobot } from '@/store/robot';
import { START_WAIT_MS, useDockView } from './dockView';

const robot = (gait_id: number, docking_status: number) => useRobot.setState({ robot: { gait_id, docking_status } } as never);
const starting = () => useDockView.getState().starting;

describe('도킹 시작을 보내고 로봇 상태가 바뀌기까지', () => {
  beforeEach(() => { vi.useFakeTimers(); useDockView.getState().hide(); });
  afterEach(() => { vi.useRealTimers(); });

  it('걷는 중이면 시작하는 중이고, 로봇이 상태를 바꾸면 끝난다', () => {
    robot(49, 0);
    useDockView.getState().start();
    expect(useDockView.getState().open).toBe(true);
    expect(starting()).toBe(true);
    robot(1, 0);
    expect(starting()).toBe(true);
    robot(12, 1);
    expect(starting()).toBe(false);
  });

  it('취소된 뒤(-5) 다시 시작했다가 또 취소돼도 시작하는 중으로 돌아가지 않는다', () => {
    robot(1, -5);
    useDockView.getState().start();
    expect(starting()).toBe(true);
    robot(12, 1);
    robot(1, -5);
    expect(starting()).toBe(false);
  });

  it('서 있지 않으면 로봇이 거절한다 — 이때 [도킹 중단](서기 명령)을 띄우면 앉은 로봇이 일어선다', () => {
    robot(0, 0);
    useDockView.getState().start();
    expect(useDockView.getState().open).toBe(true);
    expect(starting()).toBe(false);
    robot(49, 0);
    useDockView.getState().start();
    robot(0, 0);
    expect(starting()).toBe(false);
  });

  it('로봇이 끝내 시작하지 않으면 그만 기다린다 — 다시 보내면 처음부터 센다', () => {
    robot(1, 0);
    useDockView.getState().start();
    vi.advanceTimersByTime(START_WAIT_MS - 1);
    useDockView.getState().start();
    vi.advanceTimersByTime(START_WAIT_MS - 1);
    expect(starting()).toBe(true);
    vi.advanceTimersByTime(1);
    expect(starting()).toBe(false);
  });

  it('화면을 닫으면 잊는다', () => {
    robot(1, 0);
    useDockView.getState().start();
    useDockView.getState().hide();
    expect(starting()).toBe(false);
  });
});

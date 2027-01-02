import { expect, it, vi } from 'vitest';
vi.mock('@/lib/connection', () => ({ connection: { putWalkSpeed: vi.fn(), putBodyTilt: vi.fn() } }));
vi.mock('@/lib/fileKv', () => ({ fileBackedStorage: { getItem: () => null, setItem: () => {}, removeItem: () => {} } }));
vi.mock('@/modules/registry', () => ({ persistedSettingKeys: [] }));
vi.mock('react-native', () => ({ Platform: { OS: 'web' } }));
import { useSettings } from './settings';
import { connection } from '@/lib/connection';

it('연결 때 로봇에 보내는 장애물 회피 값은 전부 저장한다 — 하나라도 빠지면 앱을 다시 켠 뒤 화면과 로봇이 갈린다', () => {
  const saved = useSettings.persist.getOptions().partialize!(useSettings.getState());
  expect(Object.keys(saved as object)).toEqual(expect.arrayContaining(
    ['obsAvoidMargin', 'obsAvoidRange', 'obsAvoidMode', 'obsHeightAdjust', 'obsHeightMargin']));
});

it('주행 막대를 놓으면 그 막대의 값만 바꾼 것으로 보낸다', () => {
  const s = useSettings.getState();
  const changed = () => vi.mocked(connection.putBodyTilt).mock.calls.map((c) => c[2]);
  s.commitWalk('max_speed');
  expect(connection.putWalkSpeed).toHaveBeenCalledWith(25);
  expect(changed()).toEqual([]);
  s.commitWalk('body_height');
  s.commitBodyTilt();
  expect(changed()).toEqual([['body_height'], ['body_tilt']]);
  s.commitWalk(); s.commitBodyTilt();
  expect(new Set(changed().slice(2).flat())).toEqual(new Set(['max_speed', 'body_height', 'body_tilt']));
});

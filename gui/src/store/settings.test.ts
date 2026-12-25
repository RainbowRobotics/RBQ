import { expect, it, vi } from 'vitest';
vi.mock('@/lib/connection', () => ({ connection: {} }));
vi.mock('@/lib/fileKv', () => ({ fileBackedStorage: { getItem: () => null, setItem: () => {}, removeItem: () => {} } }));
vi.mock('@/modules/registry', () => ({ persistedSettingKeys: [] }));
vi.mock('react-native', () => ({ Platform: { OS: 'web' } }));
import { useSettings } from './settings';

it('연결 때 로봇에 보내는 장애물 회피 값은 전부 저장한다 — 하나라도 빠지면 앱을 다시 켠 뒤 화면과 로봇이 갈린다', () => {
  const saved = useSettings.persist.getOptions().partialize!(useSettings.getState());
  expect(Object.keys(saved as object)).toEqual(expect.arrayContaining(
    ['obsAvoidMargin', 'obsAvoidRange', 'obsAvoidMode', 'obsHeightAdjust', 'obsHeightMargin']));
});

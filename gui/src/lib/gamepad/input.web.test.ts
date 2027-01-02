import { afterAll, expect, it, vi } from 'vitest';

vi.stubGlobal('window', { addEventListener: () => {} });
const pad = (index: number, id: string, mapping: string) => ({ index, id, mapping, buttons: [], axes: [0, 0, 0, 0] });
vi.stubGlobal('navigator', {
  getGamepads: () => [pad(0, 'Xbox (STANDARD GAMEPAD Vendor: 045e Product: 02ea)', 'standard'), null, pad(2, 'Atari (Vendor: 3250 Product: 1002)', '')],
});
afterAll(() => { vi.unstubAllGlobals(); });

it('표준 배치로 맞춰 준 패드와 모르는 패드를 가른다', async () => {
  const { gamepadInput } = await import('./input.web');
  expect(gamepadInput.getDevices().map((d) => [d.id, d.standard])).toEqual([[0, true], [2, false]]);
});

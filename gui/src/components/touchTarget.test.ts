import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const src = (p: string) => readFileSync(fileURLToPath(new URL(p, import.meta.url)), 'utf8');
const tagWith = (s: string, mark: string) => {
  const at = s.indexOf(mark);
  expect(at, mark).toBeGreaterThan(0);
  return s.slice(s.lastIndexOf('<View', at), s.indexOf('style=', at));
};

describe('locationX/Y 로 자리를 재는 View 는 자식이 터치를 받지 않는다', () => {
  it('PTZ 배율 칸', () => expect(tagWith(src('./control/PtzOverlay.tsx'), '{...zonePan.panHandlers}')).toContain('pointerEvents="box-only"'));
  it('앞발 속도 슬라이더', () => expect(tagWith(src('./panels/FrontFootWorkspace.tsx'), 'onResponderGrant={grant}')).toContain('pointerEvents="box-only"'));
});

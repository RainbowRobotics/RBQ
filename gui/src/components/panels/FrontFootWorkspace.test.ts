import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const src = readFileSync(fileURLToPath(new URL('./FrontFootWorkspace.tsx', import.meta.url)), 'utf8');

describe('앞발 조작 화면은 닫히는 중에 아무것도 그리지 않는다', () => {
  it('닫는 조건 하나로 화면 닫기와 그리기 중단을 같이 가른다', () => {
    expect(src).toContain('const exiting = focused && gaitId != null && !inGait && !switching;');
    expect(src).toContain('if (exiting) onExit();');
  });
  it('화면을 그리기 전에 빠져나간다', () => {
    const stop = src.indexOf('if (exiting) return null;');
    expect(stop).toBeGreaterThan(0);
    expect(stop).toBeLessThan(src.indexOf('testID="front-foot-workspace"'));
  });
});

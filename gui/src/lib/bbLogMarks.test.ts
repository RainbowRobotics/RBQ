import { describe, expect, it } from 'vitest';
import { logMarks } from '@/lib/bbLogMarks';

const sess = (logs: { epochMs: number; level: string }[]) =>
  ({ logs, startEpochMs: 1000, tickMs: 10, frameCount: 3001 }) as any;

describe('logMarks — 재생바 ERROR·FATAL 표시', () => {
  it('ERROR·FATAL 만, 세션 안 시각만 비율로', () => {
    const m = logMarks(sess([
      { epochMs: 999, level: 'ERROR' },
      { epochMs: 1000, level: 'ERROR' },
      { epochMs: 16000, level: 'WARNING' },
      { epochMs: 16000, level: 'FATAL' },
      { epochMs: 31000, level: 'ERROR' },
      { epochMs: 31001, level: 'FATAL' },
    ]));
    expect(m.map((x) => [x.pos, x.level])).toEqual([[0, 'ERROR'], [0.5, 'FATAL'], [1, 'ERROR']]);
  });
  it('같은 칸에 겹치면 FATAL 이 남는다', () => {
    const m = logMarks(sess([{ epochMs: 16000, level: 'ERROR' }, { epochMs: 16010, level: 'FATAL' }, { epochMs: 16020, level: 'ERROR' }]));
    expect(m).toHaveLength(1);
    expect(m[0].level).toBe('FATAL');
  });
});

import { describe, it, expect } from 'vitest';
import { normalizeTimeSync } from './timeSync';

describe('normalizeTimeSync', () => {
  it('reads the body', () => {
    expect(normalizeTimeSync({ time_sync: { supported: true, enabled: false, synchronized: true }, status: 'ok' }))
      .toEqual({ supported: true, enabled: false, synchronized: true });
  });
  it('refuses another shape', () => {
    expect(normalizeTimeSync(null)).toBeNull();
    expect(normalizeTimeSync({ time_sync: { enabled: 'yes' } })).toBeNull();
    expect(normalizeTimeSync({ error: 'not found' })).toBeNull();
  });
});

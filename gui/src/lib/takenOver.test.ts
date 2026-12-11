import { describe, expect, it } from 'vitest';
import { takenOverBy } from './takenOver';

describe('takenOverBy', () => {
  it('reads the address from the robot notice', () => {
    expect(takenOverBy('{"t":"superseded","by":"192.168.0.105"}')).toBe('192.168.0.105');
  });
  it('gives an empty address when the robot names none', () => {
    expect(takenOverBy('{"t":"superseded"}')).toBe('');
  });
  it('ignores state, hello and broken frames', () => {
    expect(takenOverBy('{"t":"s","q":[0]}')).toBeNull();
    expect(takenOverBy('{"t":"hello","robot":"x"}')).toBeNull();
    expect(takenOverBy('{"t":"superseded"')).toBeNull();
    expect(takenOverBy('')).toBeNull();
  });
});

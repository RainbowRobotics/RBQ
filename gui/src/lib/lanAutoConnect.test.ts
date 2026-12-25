import { describe, it, expect } from 'vitest';
import { autoConnectFound, type FoundRobot } from './lanAutoConnect';

const base: FoundRobot = { foundKey: 'RBQ10-001', selectedSerial: 'RBQ10-001', conn: 'disconnected', userDisconnected: false, link: 'wired', alreadyTried: null };

describe('autoConnectFound — connect by itself only over a cable to the selected robot', () => {
  it('wired + selected robot + idle → connects', () => {
    expect(autoConnectFound(base)).toBe(true);
  });
  it('WiFi keeps the [연결] strip (user 11-17) — every robot is .10, a WiFi change can mean another robot', () => {
    expect(autoConnectFound({ ...base, link: 'wifi' })).toBe(false);
  });
  it('unknown link (browser on another device, Windows, old proxy, no network info) keeps the strip', () => {
    expect(autoConnectFound({ ...base, link: 'unknown' })).toBe(false);
  });
  it('another robot on the cable keeps the strip — never a robot the user did not select', () => {
    expect(autoConnectFound({ ...base, foundKey: 'RBQ10-005' })).toBe(false);
  });
  it('no selection, or a selection without a real serial (addr:/ssid:/pending:/sim → null) keeps the strip', () => {
    expect(autoConnectFound({ ...base, selectedSerial: null })).toBe(false);
  });
  it('already connecting/connected is not this rule — the same-robot route change (adoptLanRobot) handles it', () => {
    expect(autoConnectFound({ ...base, conn: 'connecting' })).toBe(false);
    expect(autoConnectFound({ ...base, conn: 'connected' })).toBe(false);
  });
  it('after [연결 끊기] it stays disconnected', () => {
    expect(autoConnectFound({ ...base, userDisconnected: true })).toBe(false);
  });
  it('once per robot until it connects or the network changes — a failing robot falls back to the strip', () => {
    expect(autoConnectFound({ ...base, alreadyTried: 'RBQ10-001' })).toBe(false);
    expect(autoConnectFound({ ...base, alreadyTried: 'RBQ10-005' })).toBe(true);
  });
});

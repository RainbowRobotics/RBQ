import { describe, it, expect } from 'vitest';
import { normalizeCanPort, formOf, canPutBody, parseCanId, parseCanData, CAN_FORM_DEFAULT, bitrateText, canIdText } from './canPort';

const RESP = {
  can_port: { enabled: true, fd: true, bitrate: 1000000, dbitrate: 2000000, restart_ms: 100, active: true, link_ok: true, pending: false,
    reject: 0, bus_state: 0, tec: 0, rec: 0, rx: 5, tx: 1, err: 0, bus_off: 0, rx_dropped: 0, tx_dropped: 0 },
  frames: [{ t_ms: 1000, tx: false, id: 0x181, eff: false, fd: false, data: [1, 2] }, { id: 'x' }],
};

describe('normalizeCanPort', () => {
  it('reads state and frames, drops broken frames', () => {
    const r = normalizeCanPort(RESP)!;
    expect(r.st.bitrate).toBe(1000000);
    expect(r.st.rx).toBe(5);
    expect(r.frames).toEqual([{ tMs: 1000, tx: false, id: 0x181, eff: false, fd: false, data: [1, 2] }]);
  });
  it('frames is null for a spectator, null for a bad answer', () => {
    expect(normalizeCanPort({ can_port: RESP.can_port })!.frames).toBeNull();
    expect(normalizeCanPort({ status: 'ok' })).toBeNull();
  });
});

describe('form', () => {
  it('uses defaults for a robot never set up', () => {
    expect(formOf({ ...normalizeCanPort(RESP)!.st, bitrate: 0 })).toEqual(CAN_FORM_DEFAULT);
  });
  it('raises the data bitrate to the bitrate, and sends 0 without FD', () => {
    expect(canPutBody(true, { fd: true, bitrate: 1000000, dbitrate: 1000000, restart: true }).dbitrate).toBe(1000000);
    expect(canPutBody(true, { fd: true, bitrate: 1000000, dbitrate: 0, restart: false })).toEqual({ enabled: true, fd: true, bitrate: 1000000, dbitrate: 1000000, restart_ms: 0 });
    expect(canPutBody(true, { ...CAN_FORM_DEFAULT }).dbitrate).toBe(0);
  });
});

describe('input', () => {
  it('parses ids', () => {
    expect(parseCanId('123', false)).toBe(0x123);
    expect(parseCanId('0x7ff', false)).toBe(0x7ff);
    expect(parseCanId('800', false)).toBeNull();
    expect(parseCanId('800', true)).toBe(0x800);
    expect(parseCanId('', false)).toBeNull();
  });
  it('parses data by frame kind', () => {
    expect(parseCanData('01 02 0a', false)).toEqual([1, 2, 10]);
    expect(parseCanData('', false)).toEqual([]);
    expect(parseCanData('1 2 3 4 5 6 7 8 9', false)).toBeNull();
    expect(parseCanData(Array(12).fill('00').join(' '), true)).toHaveLength(12);
    expect(parseCanData(Array(9).fill('00').join(' '), true)).toBeNull();
    expect(parseCanData('zz', false)).toBeNull();
  });
  it('formats', () => {
    expect(bitrateText(500000)).toBe('500 kbps');
    expect(bitrateText(2000000)).toBe('2 Mbps');
    expect(canIdText(0x12, false)).toBe('012');
  });
});

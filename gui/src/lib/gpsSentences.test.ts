import { describe, expect, it } from 'vitest';
import { drpvaFields, nmeaDeg, parseGga, parseGst, parseInspvax, parseRmc } from './gpsSentences';

const GGA = '$GNGGA,091926.90,3629.73624342,N,12719.74068529,E,2,05,3.9,95.0958,M,24.3431,M,0.9,67*6F';
const RMC = '$GNRMC,091926.90,A,3629.73624342,N,12719.74068529,E,0.128,183.9,101226,8.4,W,D,C*5D';
const GST = '$GPGST,091926.90,1.68,15.46,6.30,120.7377,10.301,13.054,26.999*5D';
const INSPVAXA = '#INSPVAXA,COM1,21071,83.0,FINE,2448,379184.900,834347,1,18;INS_ALIGNING,NONE,0.00000000000,0.000000000000,-17.0000,17.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0.000000000,0.000000000,0.000000000,0.000000000,0.000000000,0.000000000,0.000000000,0.000000000,0.000000000,0,1,0*4b280157';
const DRPVAA = '#DRPVAA,COM1,21071,89.0,FINE,2448,379690.200,1339647,1,18;INSUFFICIENT_OBS,NONE,ERROR,0,127,0,0,0.000*8ed0f50f';

describe('gpsSentences', () => {
  it('NMEA 위경도 → 십진 도', () => {
    expect(nmeaDeg('3629.73624342', 'N')).toBeCloseTo(36.495604, 5);
    expect(nmeaDeg('12719.74068529', 'E')).toBeCloseTo(127.329011, 5);
    expect(nmeaDeg('3723.2475', 'S')).toBeCloseTo(-37.387458, 5);
    expect(nmeaDeg('', 'N')).toBeNull();
  });

  it('GGA', () => {
    const g = parseGga(GGA);
    expect(g.time).toBe('09:19:26.90');
    expect(g.quality).toBe(2);
    expect(g.sats).toBe(5);
    expect(g.hdop).toBe(3.9);
    expect(g.alt).toBeCloseTo(95.0958);
    expect(g.age).toBe(0.9);
  });

  it('RMC — 노트를 km/h 로, 날짜 ddmmyy → ISO', () => {
    const r = parseRmc(RMC);
    expect(r.valid).toBe(true);
    expect(r.speedKmh).toBeCloseTo(0.128 * 1.852);
    expect(r.course).toBe(183.9);
    expect(r.date).toBe('2026-12-10');
  });

  it('GST — 위도·경도·고도 표준편차', () => {
    const s = parseGst(GST);
    expect(s.rms).toBe(1.68);
    expect([s.latSd, s.lonSd, s.altSd]).toEqual([10.301, 13.054, 26.999]);
  });

  it('INSPVAXA — 본문은 ; 뒤, 체크섬 제거', () => {
    const v = parseInspvax(INSPVAXA);
    expect(v.insStatus).toBe('INS_ALIGNING');
    expect(v.posType).toBe('NONE');
    expect(v.height).toBe(-17);
    expect(v.undulation).toBe(17);
    expect(v.azimuthSd).toBe(0);
  });

  it('DRPVAA — 번호만', () => {
    expect(drpvaFields(DRPVAA)).toEqual(['INSUFFICIENT_OBS', 'NONE', 'ERROR', '0', '127', '0', '0', '0.000']);
    expect(drpvaFields('#DRPVAA,COM1')).toEqual([]);
  });
});

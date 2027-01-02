
export type GpsSentenceType = 'GGA' | 'RMC' | 'GST' | 'INSPVAXA' | 'DRPVAA';
export type GpsResp = { sentences: Partial<Record<GpsSentenceType, { line: string; age_ms: number }>> };

function nmeaFields(line: string): string[] {
  return line.replace(/\*[0-9A-Fa-f]*\s*$/, '').split(',');
}
function unicoreBody(line: string): string[] {
  const semi = line.indexOf(';');
  return semi < 0 ? [] : line.slice(semi + 1).replace(/\*[0-9A-Fa-f]*\s*$/, '').split(',');
}

const num = (s: string | undefined): number | null => {
  if (s == null || s.trim() === '') return null;
  const v = Number(s);
  return Number.isFinite(v) ? v : null;
};

export function nmeaDeg(v: string | undefined, hemi: string | undefined): number | null {
  const n = num(v);
  if (n == null) return null;
  const deg = Math.floor(n / 100);
  const d = deg + (n - deg * 100) / 60;
  return hemi === 'S' || hemi === 'W' ? -d : d;
}

const hms = (s: string | undefined) => (s && s.length >= 6 ? `${s.slice(0, 2)}:${s.slice(2, 4)}:${s.slice(4)}` : null);

export const GGA_QUALITY: Record<number, string> = {
  0: '무효', 1: 'GPS', 2: 'DGPS', 3: 'PPS', 4: 'RTK Fixed', 5: 'RTK Float', 6: '추정(DR)', 7: '수동', 8: '시뮬레이션',
};

export type Gga = { time: string | null; lat: number | null; lon: number | null; quality: number | null; sats: number | null; hdop: number | null; alt: number | null; age: number | null };
export function parseGga(line: string): Gga {
  const f = nmeaFields(line);
  return {
    time: hms(f[1]), lat: nmeaDeg(f[2], f[3]), lon: nmeaDeg(f[4], f[5]), quality: num(f[6]), sats: num(f[7]),
    hdop: num(f[8]), alt: num(f[9]), age: num(f[13]),
  };
}

export type Rmc = { time: string | null; valid: boolean; speedKmh: number | null; course: number | null; date: string | null; mode: string | null };
export function parseRmc(line: string): Rmc {
  const f = nmeaFields(line);
  const kn = num(f[7]);
  const d = f[9];
  return {
    time: hms(f[1]), valid: f[2] === 'A', speedKmh: kn == null ? null : kn * 1.852, course: num(f[8]),
    date: d && d.length === 6 ? `20${d.slice(4, 6)}-${d.slice(2, 4)}-${d.slice(0, 2)}` : null, mode: f[12] || null,
  };
}

export type Gst = { time: string | null; rms: number | null; latSd: number | null; lonSd: number | null; altSd: number | null };
export function parseGst(line: string): Gst {
  const f = nmeaFields(line);
  return { time: hms(f[1]), rms: num(f[2]), latSd: num(f[6]), lonSd: num(f[7]), altSd: num(f[8]) };
}

export type Inspvax = {
  insStatus: string | null; posType: string | null;
  lat: number | null; lon: number | null; height: number | null; undulation: number | null;
  vn: number | null; ve: number | null; vu: number | null;
  roll: number | null; pitch: number | null; azimuth: number | null;
  latSd: number | null; lonSd: number | null; heightSd: number | null;
  vnSd: number | null; veSd: number | null; vuSd: number | null;
  rollSd: number | null; pitchSd: number | null; azimuthSd: number | null;
};
export function parseInspvax(line: string): Inspvax {
  const b = unicoreBody(line);
  const n = (i: number) => num(b[i]);
  return {
    insStatus: b[0] || null, posType: b[1] || null,
    lat: n(2), lon: n(3), height: n(4), undulation: n(5),
    vn: n(6), ve: n(7), vu: n(8), roll: n(9), pitch: n(10), azimuth: n(11),
    latSd: n(12), lonSd: n(13), heightSd: n(14), vnSd: n(15), veSd: n(16), vuSd: n(17),
    rollSd: n(18), pitchSd: n(19), azimuthSd: n(20),
  };
}

export function drpvaFields(line: string): string[] {
  return unicoreBody(line);
}

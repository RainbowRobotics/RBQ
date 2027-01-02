
export type V3 = [number, number, number];

export const GUARD_ENV = {
  arches: [[-0.1865, -0.1665], [-0.0925, -0.0725]] as const,
  half: 0.0768,
  floor: 0.0605,
  top: 0.1105,
  slabZ: 0.085,
} as const;

export const ANT_NECK = {
  sma: [0.0928, 0.058, 0.031] as V3,
  end: [0.106, 0.09, 0.023] as V3,
  yaw: (35 * Math.PI) / 180, pitch: (4 * Math.PI) / 180,
  lead: 0.01, tail: 0.016,
};
export const antennaDir = (): V3 => {
  const { yaw, pitch } = ANT_NECK;
  return [Math.cos(yaw) * Math.cos(pitch), Math.sin(yaw) * Math.cos(pitch), Math.sin(pitch)];
};
export function antennaNeck(): [V3, V3, V3, V3] {
  const { sma, end, lead, tail } = ANT_NECK, d = antennaDir();
  return [sma, [sma[0] + lead, sma[1], sma[2]], [end[0] - d[0] * tail, end[1] - d[1] * tail, end[2] - d[2] * tail], end];
}
export const ANT_LEN = 0.122;

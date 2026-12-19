export const STAIR_COLUMNS_MAGIC = 0x3153;
export const STAIR_MAP_ONLY_MAGIC = 0x4d53;
export const STAIR_ARCHIVE_MARKER = 73;
const COLUMNS = 402;
const ROWS = 202;
const CELL = 0.01;
const DISPLAY_TRIM_COLUMNS = 50;

function expandHeights(runs: number, values: Float32Array): Float32Array | null {
  if (!Number.isInteger(runs) || runs < 0 || runs >= COLUMNS / 2) return null;
  const n = runs ? 2 * runs : COLUMNS;
  if (values.length < n || !values.subarray(0, n).every(Number.isFinite)) return null;
  if (!runs) return values.subarray(0, COLUMNS);
  const heights = new Float32Array(COLUMNS);
  let start = 0;
  for (let i = 0; i < runs; ++i) {
    const end = values[2*i];
    if (!Number.isInteger(end) || end <= start || end > COLUMNS) return null;
    heights.fill(values[2*i+1], start, end);
    start = end;
  }
  return start === COLUMNS ? heights : null;
}

type EdgeMask = { bits: Uint8Array; row0: number; row1: number };

function bars(tf: Float32Array, heights: Float32Array | null, at: number, firstHeightColumn = 0, edges?: EdgeMask) {
  if (!heights || !tf.every(Number.isFinite)) return null;
  const y0 = (-ROWS/2 - 0.5) * CELL;
  const y1 = y0 + ROWS * CELL;
  const first = DISPLAY_TRIM_COLUMNS, end = COLUMNS - DISPLAY_TRIM_COLUMNS;
  const positions = new Float32Array((end-first)*6);
  const edgePositions: number[] = [];
  for (let u = first; u < end; ++u) {
    const x = (u - COLUMNS/2) * CELL;
    const offset = (u-first)*6;
    const bit = u-firstHeightColumn;
    const marked = edges && (edges.bits[bit>>3] & (1 << (bit%8)));
    const edgeOffset = edgePositions.length;
    for (let axis = 0; axis < 3; ++axis) {
      const k = axis * 4;
      const centre = tf[k]*x + tf[k+2]*heights[u-firstHeightColumn] + tf[k+3];
      positions[offset+axis] = centre + tf[k+1]*y0;
      positions[offset+3+axis] = centre + tf[k+1]*y1;
      if (marked) {
        edgePositions[edgeOffset+axis] = centre + tf[k+1]*(y0 + edges.row0*CELL);
        edgePositions[edgeOffset+3+axis] = centre + tf[k+1]*(y0 + edges.row1*CELL);
      }
    }
  }
  const stairEdges = edges && { positions: Float32Array.from(edgePositions), w: null, count: edgePositions.length/3, at };
  return { positions, w: null, count: positions.length/3, at, stairColumns: true, stairEdges };
}

export function archivedStairColumns(tf: Float32Array, src: Float32Array, at: number) {
  const heights = expandHeights(src[0], src.subarray(4));
  if (!heights) return null;
  const base = 4 + 4*Math.ceil((src[0] ? 2*src[0] : COLUMNS)/4);
  if (src.length <= base) return bars(tf, heights, at);
  const tail = src.subarray(base);
  const [row0,row1] = tail;
  if (tail.length !== 2 + Math.ceil(COLUMNS/16) || !tail.every(Number.isInteger)
      || row0 < 0 || row1 < row0 || row1 > ROWS) return null;
  const bits = new Uint8Array(Math.ceil(COLUMNS/8));
  for (let i=2; i<tail.length; ++i) {
    if (tail[i] < 0 || tail[i] > 65535) return null;
    bits[2*(i-2)] = tail[i] & 255;
    if (2*(i-2)+1 < bits.length) bits[2*(i-2)+1] = tail[i] >>> 8;
  }
  return bars(tf, heights, at, 0, {bits,row0,row1});
}

export function decodeStairColumns(data: ArrayBuffer, at: number) {
  if (data.byteLength < 39 || data.byteLength > 2048) return null;
  const h = new DataView(data), bytes = new Uint8Array(data);
  const magic = h.getUint16(0,true);
  if ((magic !== STAIR_COLUMNS_MAGIC && magic !== STAIR_MAP_ONLY_MAGIC) || h.getUint16(2,true) !== 0x82) return null;
  const trim = bytes[36] & 0x80 ? DISPLAY_TRIM_COLUMNS : 0;
  const size = COLUMNS - 2 * trim;
  const mask = new Uint8Array(Math.ceil((size-1)/8));
  const hasEdges = !!(bytes[36] & 0x40);
  const maskBytes = bytes[36] & 0x3f;
  const end = 37 + maskBytes;
  if (maskBytes > mask.length || end > bytes.length) return null;
  if (maskBytes === mask.length) {
    mask.set(bytes.subarray(37,end));
  } else {
    let written = 0;
    for (let i=37; i<end;) {
      const value = bytes[i++];
      const repeat = (value === 0 || value === 255) ? bytes[i++] : 1;
      if (i > end || !repeat || written+repeat > mask.length) return null;
      mask.fill(value,written,written+repeat);
      written += repeat;
    }
    if (written !== mask.length) return null;
  }
  let bit = end*8;
  function read(n: number) {
    if (bit+n > bytes.length*8) throw new RangeError('truncated Stair');
    let value = 0, shift = 0;
    while (shift<n) {
      const take = Math.min(8-(bit%8),n-shift);
      value |= ((bytes[bit>>3] >>> (bit%8)) & ((1<<take)-1)) << shift;
      bit += take;
      shift += take;
    }
    return value >>> 0;
  }
  const heights = new Float32Array(size), bits = new Uint32Array(heights.buffer);
  let last = h.getUint32(32,true), changed = 0, k = 0;
  try {
    for (let u=0; u<size; ++u) {
      if (u && (mask[(u-1)>>3] & (1<<((u-1)%8)))) {
        if (changed++ % 16 === 0) k = read(5);
        let q = 0;
        while (q<4 && read(1)) ++q;
        if (q === 4) last = read(32);
        else {
          const zigzag = ((q << k) | read(k)) >>> 0;
          last = (last + ((zigzag >>> 1) ^ -(zigzag & 1))) >>> 0;
        }
      }
      bits[u] = last;
    }
  } catch {
    return null;
  }
  if (!heights.every(Number.isFinite)) return null;
  const tail = bytes.subarray(Math.ceil(bit/8));
  let edges: EdgeMask | undefined;
  if (hasEdges) {
    if (tail.length === 1 && tail[0] === 255) {
      edges = { bits: tail.subarray(0,0), row0: 0, row1: 0 };
    } else {
      if (tail.length !== 2 + Math.ceil(size/8) || tail[0] >= tail[1] || tail[1] > ROWS) return null;
      edges = { bits: tail.subarray(2), row0: tail[0], row1: tail[1] };
    }
  } else if (tail.length) return null;

  let [x,y,z,w,tx,ty,tz] = new Float32Array(data,4,7);
  const norm = Math.hypot(x,y,z,w);
  if (!(norm > .999 && norm < 1.001)) return null;
  x/=norm; y/=norm; z/=norm; w/=norm;
  const tf = Float32Array.of(
    1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), tx,
    2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), ty,
    2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), tz,
    0, 0, 0, 1,
  );
  return bars(tf,heights,at,trim,edges);
}

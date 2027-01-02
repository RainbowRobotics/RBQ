import { Component, useEffect, useMemo, useRef, useState, type ReactNode } from 'react';
import { View, Text, PanResponder } from 'react-native';
import { useTheme } from '@/theme';
import { Canvas, useFrame } from '@/lib/r3fCanvas';
import { useRobotMeshes, useAttMeshes, type AttMeshKey } from '@/lib/robotMeshes';
import { MeshPart, Leg } from '@/components/RobotModel3D';
import * as THREE from 'three';
import type { Object3D } from 'three';
import { LEGS, d2r } from '@/lib/robotPose';
import { clampAxis, type Axis, type PayloadRow } from '@/lib/payload';
import {
  stackOf, rearDz, lidarTf, housingOf, defaultCom, PTZ_MOUNT, BOX_HALF, STACK_X,
  stackTop, DRAW_FLOOR, drawDrop, MID_DROP, REAR_LIDAR_SLOTS, OUSTER_CAGE_BASE, ESTOP_HALF, ESTOP_PLATE_X,
  type Mat4, type StackBox, type LivoxModel,
} from '@/lib/mountTf';
import { antennaNeck, antennaDir } from '@/lib/payloadAntenna';
import { t } from '@/lib/i18n';
import { payloadMountParts, type PayloadMountPart } from '@/modules/registry';

function Axis({ rot, color, len = 0.55 }: { rot: [number, number, number]; color: string; len?: number }) {
  return (
    <group rotation={rot}>
      <mesh position={[0, len / 2, 0]}>
        <cylinderGeometry args={[0.006, 0.006, len, 8]} />
        <meshBasicMaterial color={color} />
      </mesh>
      <mesh position={[0, len, 0]}>
        <coneGeometry args={[0.02, 0.06, 10]} />
        <meshBasicMaterial color={color} />
      </mesh>
    </group>
  );
}

function SlotMarker({ p, color, box }: {
  p: { x: number; y: number; z: number }; color: string; box: boolean;
}) {
  return (
    <mesh position={[p.x, p.z, -p.y]}>
      {box
        ? <boxGeometry args={[0.05, 0.05, 0.05]} />
        : <cylinderGeometry args={[0.032, 0.032, 0.05, 14]} />}
      <meshBasicMaterial color={color} />
    </mesh>
  );
}

const S = new THREE.Matrix4().set(1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1);
const S_INV = S.clone().invert();

function TfGroup({ tf, children }: { tf: Mat4; children: ReactNode }) {
  const m = useMemo(() => {
    const e = tf.flat();
    const T = new THREE.Matrix4().set(e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9], e[10], e[11], 0, 0, 0, 1);
    return S.clone().multiply(T).multiply(S_INV);
  }, [tf]);
  return <group matrixAutoUpdate={false} matrix={m}>{children}</group>;
}

const shifted = (tf: Mat4, off: [number, number, number]): Mat4 =>
  tf.map((r, i) => (i < 3 ? r.map((v, j) => (j === 3 ? v + off[i] : v)) : r));

export const SEL = '#8fd0ff';
const SEL_GLOW = 0.45;
const glow = (selected: boolean) => ({ emissive: selected ? SEL : '#000000', emissiveIntensity: selected ? SEL_GLOW : 0 });

export function PtzMarker({ tf, obj, selected }: { tf: Mat4; obj: Object3D; selected: boolean }) {
  const { node, mat } = useMemo(() => {
    const material = new THREE.MeshStandardMaterial({ color: '#d3d7dc', metalness: 0.1, roughness: 0.55, transparent: true });
    const clone = obj.clone(true);
    clone.traverse((o: any) => { if (o.isMesh) { o.material = material; o.renderOrder = 1; } });
    return { node: clone, mat: material };
  }, [obj]);
  useEffect(() => { const g = glow(selected); mat.emissive.set(g.emissive); mat.emissiveIntensity = g.emissiveIntensity; }, [mat, selected]);
  useEffect(() => () => mat.dispose(), [mat]);
  return (
    <TfGroup tf={tf}>
      <group rotation={[-Math.PI / 2, 0, 0]} scale={[0.001, 0.001, 0.001]}><primitive object={node} /></group>
    </TfGroup>
  );
}

const MESH_FOR: Record<string, AttMeshKey> = {
  PTZ_CAM: 'ptz', LIDAR_LIVOX1: 'mid360', LIDAR_LIVOX2: 'mid360', LIDAR_OUSTER: 'ouster',
};
export const SENSOR_ROT: Record<string, [number, number, number]> = {
  mid360: [0, 0, 0], ouster: [-Math.PI / 2, 0, 0],
};
const NO_ROT: [number, number, number] = [0, 0, 0];
const MID360_SPIN: Record<string, [number, number, number]> = {
  LIDAR_LIVOX1: [0, Math.PI, 0], LIDAR_LIVOX2: [0, 0, 0],
};

export type MountView = { boxes: StackBox[]; livox: { front: LivoxModel; rear: LivoxModel } };

const withZ = (tf: Mat4, z: number): Mat4 => tf.map((r, i) => (i === 2 ? [r[0], r[1], r[2], z] : r));

function mountPose(r: PayloadRow, mv: MountView, livoxCage = false): Mat4 | null {
  const d = defaultCom(r, mv.boxes);
  const rear = REAR_LIDAR_SLOTS.includes(r.name);
  const off: [number, number, number] = [r.x - d[0], r.y - d[1], rear ? Math.max(0, r.z - d[2]) : r.z - d[2]];
  const dz = rearDz(mv.boxes);
  const top = stackTop(mv.boxes);
  const rearFloor = top === null ? DRAW_FLOOR.plate : top - drawDrop(mv.boxes);
  if (r.name === 'PTZ_CAM') {
    return shifted([[1, 0, 0, PTZ_MOUNT[0]], [0, 1, 0, PTZ_MOUNT[1]], [0, 0, 1, PTZ_MOUNT[2]], [0, 0, 0, 1]], off);
  }
  if (r.name === 'LIDAR_OUSTER') return shifted(withZ(lidarTf('os1', false, dz), rearFloor + OUSTER_CAGE_BASE), off);
  if (r.name === 'LIDAR_LIVOX1' || r.name === 'LIDAR_LIVOX2') {
    const front = r.name === 'LIDAR_LIVOX1';
    const z = (front ? DRAW_FLOOR.front : rearFloor) + MID_DROP;
    if (livoxCage) return shifted(withZ(lidarTf('mid360s', front, dz), z), off);
    const model = front ? mv.livox.front : mv.livox.rear;
    return shifted(withZ(housingOf(lidarTf(model, front, dz), model, front), z), off);
  }
  return null;
}

export function SensorMarker({ tf, obj, rot, selected, part }: {
  tf: Mat4; obj: Object3D; rot: [number, number, number]; selected: boolean;
  part?: Object3D;
}) {
  const { node, meshes } = useMemo(() => {
    const clone = new THREE.Group();
    const sensor = new THREE.Group();
    sensor.rotation.set(rot[0], rot[1], rot[2]);
    sensor.add(obj.clone(true));
    clone.add(sensor);
    if (part) clone.add(part.clone(true));
    const list: { mesh: any; mat: any; sel: any }[] = [];
    clone.traverse((o: any) => {
      if (!o.isMesh) return;
      const sel = o.material?.emissive ? o.material.clone() : new THREE.MeshBasicMaterial({ color: SEL });
      if (sel.emissive) { sel.emissive.set(SEL); sel.emissiveIntensity = SEL_GLOW; }
      const mat = o.material.clone();
      mat.transparent = sel.transparent = true;
      o.renderOrder = 1;
      list.push({ mesh: o, mat, sel });
    });
    return { node: clone, meshes: list };
  }, [obj, part, rot]);
  useEffect(() => () => { for (const m of meshes) { m.sel.dispose(); m.mat.dispose(); } }, [meshes]);
  useEffect(() => {
    for (const m of meshes) m.mesh.material = selected ? m.sel : m.mat;
  }, [meshes, selected]);
  return <TfGroup tf={tf}><primitive object={node} /></TfGroup>;
}

const mountPartCache: Partial<Record<PayloadMountPart['mesh'], Object3D>> = {};
function useMountPart(mesh: PayloadMountPart['mesh'], want: boolean): Object3D | undefined {
  const [, bump] = useState(0);
  useEffect(() => {
    const def = payloadMountParts.find((x) => x.mesh === mesh);
    if (!want || !def || mountPartCache[mesh]) return;
    let alive = true;
    def.load().then((o) => { mountPartCache[mesh] = o; if (alive) bump((n) => n + 1); })
      .catch((e) => console.warn('[payload] 덧붙임 메시 실패:', mesh, e?.message ?? String(e)));
    return () => { alive = false; };
  }, [mesh, want]);
  return want ? mountPartCache[mesh] : undefined;
}

const ANT_PROFILE = [[0, 0], [0.003, 0], [0.0075, 0.014], [0.0075, 0.024], [0.0062, 0.026], [0.0062, 0.042], [0.0068, 0.044],
  [0.0062, 0.046], [0.0062, 0.114], [0.0048, 0.119], [0.0022, 0.1215], [0, 0.122]];
const ANT_YAW = d2r(25), ANT_PITCH = d2r(8);

type Parts = { group: THREE.Group; lit: THREE.MeshStandardMaterial[]; dispose: () => void };

function buildModule(key: StackBox['key'], h: number): Parts {
  const [hx, hy] = BOX_HALF[key === 'pc' ? 'pc' : 'comm'];
  const W = hx * 2, D = hy * 2, f = hx + 0.001;
  const geos: THREE.BufferGeometry[] = [];
  const mats: THREE.Material[] = [];
  const std = (color: string, metalness = 0.1, roughness = 0.6) => {
    const m = new THREE.MeshStandardMaterial({ color, metalness, roughness }); mats.push(m); return m;
  };
  const body = std('#c2c8cf'), lid = std('#e2e6ea', 0.1, 0.5), port = std('#2e3237', 0, 0.6);
  const gold = std('#d4af4f', 0.3, 0.35), rubber = std('#3a3e44', 0, 0.8);
  const led = new THREE.MeshBasicMaterial({ color: '#3ddc84' }); mats.push(led);
  const g = new THREE.Group();
  const add = (geo: THREE.BufferGeometry, mat: THREE.Material, x = 0, y = 0, z = 0) => {
    geos.push(geo); const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); g.add(m); return m;
  };
  const box = (sx: number, sy: number, sz: number, mat: THREE.Material, x = 0, y = 0, z = 0) => add(new THREE.BoxGeometry(sx, sy, sz), mat, x, y, z);
  const antenna = (y: number, z: number, side: number, len = 1) => {
    const sma = add(new THREE.CylinderGeometry(0.004, 0.004, 0.009, 10), gold, hx + 0.0045, y, z);
    sma.rotation.z = -Math.PI / 2;
    const geo = new THREE.LatheGeometry(ANT_PROFILE.map(([r, yy]) => new THREE.Vector2(r, yy * len)), 18);
    const d = new THREE.Vector3(Math.cos(ANT_YAW) * Math.cos(ANT_PITCH), Math.sin(ANT_PITCH), side * Math.sin(ANT_YAW) * Math.cos(ANT_PITCH));
    add(geo, rubber, hx + 0.009, y, z).quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d);
  };
  box(W, h - 0.003, D, body);
  box(W - 0.004, 0.003, D - 0.004, lid, 0, h / 2 - 0.0015, 0);
  const shell = new THREE.BoxGeometry(W, h, D), edgeGeo = new THREE.EdgesGeometry(shell);
  geos.push(shell);
  const edge = new THREE.LineBasicMaterial({ color: '#4a5058' });
  geos.push(edgeGeo); mats.push(edge); g.add(new THREE.LineSegments(edgeGeo, edge));
  const smaY = Math.min(0.031 - h / 2, h / 2 - 0.006);
  const neckAntenna = (side: number) => {
    const at = ([fw, sd, up]: number[]) => new THREE.Vector3(fw, up - h / 2, side * sd);
    const [p0, p1, p2, p3] = antennaNeck().map(at);
    const sma = add(new THREE.CylinderGeometry(0.004, 0.004, 0.009, 10), gold, hx + 0.0045, p0.y, p0.z);
    sma.rotation.z = -Math.PI / 2;
    add(new THREE.TubeGeometry(new THREE.CubicBezierCurve3(p0, p1, p2, p3), 24, 0.0024, 8, false), rubber);
    const [df, ds, du] = antennaDir();
    const geo = new THREE.LatheGeometry(ANT_PROFILE.map(([r, yy]) => new THREE.Vector2(r, yy)), 18);
    add(geo, rubber, p3.x, p3.y, p3.z).quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(df, du, side * ds));
  };
  if (key === 'comm') {
    box(0.004, 0.012, 0.05, port, f, -0.004, 0);
    neckAntenna(-1);
    neckAntenna(1);
  } else if (key === 'gps') {
    box(0.004, 0.01, 0.03, port, f, -0.004, -0.03);
    add(new THREE.SphereGeometry(0.0025, 8, 6), led, f, 0.006, 0.045);
    antenna(smaY, 0.012, 1, 0.6);
  } else if (key === 'hub') {
    for (const z of [-0.045, -0.015, 0.015, 0.045]) box(0.004, 0.012, 0.016, port, f, -0.002, z);
  } else {
    box(0.004, 0.006, 0.014, port, f, -0.008, -0.05);
    box(0.004, 0.006, 0.014, port, f, -0.008, -0.025);
    box(0.004, 0.008, 0.018, port, f, -0.008, 0.04);
    for (const x of [-0.04, -0.024, -0.008, 0.008, 0.024, 0.04]) box(0.004, 0.0008, D * 0.6, port, x, h / 2 + 0.0002, 0);
  }
  for (const m of mats) m.transparent = true;
  g.traverse((o) => { o.renderOrder = 1; });
  return {
    group: g, lit: [body, lid, gold, rubber],
    dispose: () => { geos.forEach((x) => x.dispose()); mats.forEach((x) => x.dispose()); },
  };
}

function ModuleBox({ b, at, selected }: { b: StackBox; at: [number, number, number]; selected: boolean }) {
  const parts = useMemo(() => buildModule(b.key, b.h), [b.key, b.h]);
  useEffect(() => () => parts.dispose(), [parts]);
  useEffect(() => {
    const gl = glow(selected);
    for (const m of parts.lit) { m.emissive.set(gl.emissive); m.emissiveIntensity = gl.emissiveIntensity; }
  }, [parts, selected]);
  return <primitive object={parts.group} position={[at[0], at[2], -at[1]]} />;
}

function TotalComMarker({ p }: { p: { x: number; y: number; z: number } }) {
  return (
    <mesh position={[p.x, p.z, -p.y]} renderOrder={10}>
      <sphereGeometry args={[0.014, 16, 12]} />
      <meshBasicMaterial color="#a855c7" transparent opacity={0.9} depthTest={false} />
    </mesh>
  );
}

export type Orbit = { yaw: number; pitch: number; dist: number };

export const ROT_PER_PX = 0.01;
export const WHEEL_GAIN = 0.0012;
export const PITCH_RANGE: [number, number] = [-1.2, 1.2];
export const DIST_RANGE: [number, number] = [0.6, 6];
export const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));

export function CameraRig({ orbit, camRef }: {
  orbit: React.MutableRefObject<Orbit>;
  camRef: React.MutableRefObject<any>;
}) {
  useFrame(({ camera }: any) => {
    const o = orbit.current;
    const r = o.dist * Math.cos(o.pitch);
    camera.position.set(r * Math.sin(o.yaw), o.dist * Math.sin(o.pitch), r * Math.cos(o.yaw));
    camera.lookAt(0, 0, 0);
    camRef.current = camera;
  });
  return null;
}

const GIZMO_ARM = 0.15;
const GIZMO_AXES: { k: Axis; rot: [number, number, number]; color: string }[] = [
  { k: 'x', rot: [0, 0, -Math.PI / 2], color: '#e8443b' },
  { k: 'z', rot: [0, 0, 0], color: '#4a9fe0' },
  { k: 'y', rot: [-Math.PI / 2, 0, 0], color: '#4caf50' },
];

function Gizmo({ p }: { p: { x: number; y: number; z: number } }) {
  return (
    <group position={[p.x, p.z, -p.y]}>
      {GIZMO_AXES.map(({ k, rot, color }) => (
        <group key={k} rotation={rot}>
          <mesh>
            <cylinderGeometry args={[0.004, 0.004, GIZMO_ARM * 2, 8]} />
            <meshBasicMaterial color={color} />
          </mesh>
          {[1, -1].map((sgn) => (
            <mesh key={sgn} position={[0, GIZMO_ARM * sgn, 0]} rotation={[sgn > 0 ? 0 : Math.PI, 0, 0]}>
              <coneGeometry args={[0.016, 0.045, 10]} />
              <meshBasicMaterial color={color} />
            </mesh>
          ))}
        </group>
      ))}
    </group>
  );
}

const axisSceneDir = (k: Axis): [number, number, number] =>
  (k === 'x' ? [1, 0, 0] : k === 'z' ? [0, 1, 0] : [0, 0, -1]);

function project(cam: any, s: [number, number, number], w: number, h: number) {
  if (!cam || w <= 0 || h <= 0) return null;
  const v = new THREE.Vector3(s[0], s[1], s[2]).project(cam);
  if (!Number.isFinite(v.x) || !Number.isFinite(v.y)) return null;
  return { x: (v.x * 0.5 + 0.5) * w, y: (1 - (v.y * 0.5 + 0.5)) * h };
}

const toScene = (p: { x: number; y: number; z: number }): [number, number, number] => [p.x, p.z, -p.y];

const SIT_RAD: number[] = [0, 90, -150, 0, 90, -150, 0, 90, -150, 0, 90, -150].map(d2r);

const BODY = { color: '#b9c6d3', emissive: '#4a5866', opacity: 0.42 };

function RobotGhost() {
  const meshes = useRobotMeshes();
  const ref = useRef<THREE.Group>(null);
  useEffect(() => {
    ref.current?.traverse((o: any) => {
      if (!o.isMesh || !o.material?.userData?.__cloned) return;
      o.material.color.set(BODY.color);
      o.material.emissive?.set(BODY.emissive);
      o.material.roughness = 0.6;
      o.material.metalness = 0;
      o.material.opacity = BODY.opacity;
    });
  });
  if (!meshes) return null;
  return (
    <group ref={ref} position={[0, 0.0, 0]}>
      <MeshPart obj={meshes.trunk} rot={[d2r(-90), 0, 0]} ghost />
      {LEGS.map((def) => (
        <Leg key={def.name} def={def} joints={SIT_RAD} meshes={meshes} tex={null} ghost />
      ))}
    </group>
  );
}

export class GlFallback extends Component<{ children: ReactNode; fallback: ReactNode }, { failed: boolean }> {
  state = { failed: false };
  static getDerivedStateFromError() { return { failed: true }; }
  render() { return this.state.failed ? this.props.fallback : this.props.children; }
}

export function PayloadPreview3D({ rows, total, selectedId = -1, onSelect, onMove, height = 260, mount }: {
  rows: PayloadRow[];
  total: { mass: number; x: number; y: number; z: number } | null;
  selectedId?: number;
  onSelect?: (id: number) => void;
  onMove?: (id: number, k: Axis, v: number) => void;
  height?: number;
  mount?: MountView;
}) {
  const { c, radius } = useTheme();
  const mv: MountView = mount ?? { boxes: stackOf(rows, { version: 'v12' }), livox: { front: 'mid360', rear: 'mid360' } };
  const ousterCage = useMountPart('ouster', rows.some((r) => r.enabled && r.name === 'LIDAR_OUSTER'));
  const midCage = useMountPart('mid360', rows.some((r) => r.enabled && MESH_FOR[r.name] === 'mid360'));
  const ptzCad = useMountPart('ptz', rows.some((r) => r.enabled && r.name === 'PTZ_CAM'));
  const boxCad = {
    comm: useMountPart('module', mv.boxes.some((b) => b.key !== 'pc' && b.key !== 'hub')),
    hub: useMountPart('hub', mv.boxes.some((b) => b.key === 'hub')),
    pc: useMountPart('pcbox', mv.boxes.some((b) => b.key === 'pc')),
  };
  const ousterOn = rows.some((r) => r.enabled && r.name === 'LIDAR_OUSTER');
  const estop = useMountPart('estop', !ousterOn);
  const lastBox = mv.boxes[mv.boxes.length - 1];
  const drawTop = stackTop(mv.boxes);
  const estopTf: Mat4 = [[1, 0, 0, lastBox ? STACK_X + BOX_HALF[lastBox.key === 'pc' ? 'pc' : 'comm'][0] - ESTOP_HALF : ESTOP_PLATE_X],
    [0, 1, 0, 0], [0, 0, 1, drawTop === null ? DRAW_FLOOR.plate : drawTop - drawDrop(mv.boxes)], [0, 0, 0, 1]];
  const att = useAttMeshes(rows.filter((r) => r.enabled && MESH_FOR[r.name])
                               .map((r) => MESH_FOR[r.name]));
  const orbit = useRef<Orbit>({ yaw: 0.7, pitch: 0.373, dist: 1.235 });
  const wrap = useRef<View>(null);
  const pinch = useRef<number | null>(null);
  const press = useRef<null | { x: number; y: number; gizmo: boolean }>(null);
  const last = useRef({ x: 0, y: 0 });
  const cam = useRef<any>(null);
  const size = useRef({ w: 0, h: 0 });
  const live = useRef({ rows, selectedId, onSelect, onMove });
  live.current = { rows, selectedId, onSelect, onMove };
  const drag = useRef<null | {
    id: number; k: Axis; start: number; unitPerPx: number; dirX: number; dirY: number;
  }>(null);

  const pickGizmo = (px: number, py: number) => {
    const { rows: rs, selectedId: sid } = live.current;
    const row = rs.find((r) => r.id === sid);
    if (!row || !row.enabled) return null;
    const { w, h } = size.current;
    const b = toScene(row);
    const base = project(cam.current, b, w, h);
    if (!base) return null;
    let best: { id: number; k: Axis; d: number } | null = null;
    for (const { k } of GIZMO_AXES) {
      const dir = axisSceneDir(k);
      for (const sgn of [1, -1]) {
        const tip = project(cam.current,
          [b[0] + dir[0] * GIZMO_ARM * sgn, b[1] + dir[1] * GIZMO_ARM * sgn, b[2] + dir[2] * GIZMO_ARM * sgn], w, h);
        if (!tip) continue;
        const armPx = Math.hypot(tip.x - base.x, tip.y - base.y);
        const radius = Math.min(26, armPx * 0.45);
        const d = Math.hypot(tip.x - px, tip.y - py);
        if (d < radius && (!best || d < best.d)) best = { id: row.id, k, d };
      }
    }
    return best;
  };

  const pickMarker = (px: number, py: number) => {
    const { w, h } = size.current;
    let bestId = -1, bestD = 44;
    for (const r of live.current.rows) {
      if (!r.enabled) continue;
      const p = project(cam.current, toScene(r), w, h);
      if (!p) continue;
      const d = Math.hypot(p.x - px, p.y - py);
      if (d < bestD) { bestD = d; bestId = r.id; }
    }
    return bestId;
  };

  const beginAxisDrag = (id: number, k: Axis) => {
    const row = live.current.rows.find((r) => r.id === id);
    if (!row) return;
    const { w, h } = size.current;
    const b = toScene(row);
    const dir = axisSceneDir(k);
    const p0 = project(cam.current, b, w, h);
    const p1 = project(cam.current, [b[0] + dir[0] * 0.1, b[1] + dir[1] * 0.1, b[2] + dir[2] * 0.1], w, h);
    if (!p0 || !p1) return;
    const lenPx = Math.hypot(p1.x - p0.x, p1.y - p0.y);
    if (lenPx < 2) return;
    drag.current = {
      id, k, start: row[k],
      unitPerPx: 0.1 / lenPx, dirX: (p1.x - p0.x) / lenPx, dirY: (p1.y - p0.y) / lenPx,
    };
  };

  const pan = useMemo(() => PanResponder.create({
    onStartShouldSetPanResponder: () => true,
    onMoveShouldSetPanResponder: () => true,
    onPanResponderGrant: (e) => {
      const { locationX: px, locationY: py } = e.nativeEvent;
      drag.current = null;
      last.current = { x: 0, y: 0 };
      pinch.current = null;
      const hit = pickGizmo(px, py);
      if (hit) beginAxisDrag(hit.id, hit.k);
      press.current = { x: px, y: py, gizmo: !!hit };
    },
    onPanResponderMove: (e, g) => {
      const dr = drag.current;
      if (dr) {
        const along = g.dx * dr.dirX + g.dy * dr.dirY;
        live.current.onMove?.(dr.id, dr.k, clampAxis(dr.start + along * dr.unitPerPx, dr.k));
        return;
      }
      const touches = e.nativeEvent.touches ?? [];
      if (touches.length >= 2) {
        const dx = touches[0].pageX - touches[1].pageX;
        const dy = touches[0].pageY - touches[1].pageY;
        const d = Math.hypot(dx, dy);
        if (pinch.current != null && d > 0) orbit.current.dist = clamp(orbit.current.dist * (pinch.current / d), ...DIST_RANGE);
        pinch.current = d;
        last.current = { x: g.dx, y: g.dy };
        return;
      }
      pinch.current = null;
      const ddx = g.dx - last.current.x;
      const ddy = g.dy - last.current.y;
      last.current = { x: g.dx, y: g.dy };
      orbit.current.yaw -= ddx * ROT_PER_PX;
      orbit.current.pitch = clamp(orbit.current.pitch + ddy * ROT_PER_PX, ...PITCH_RANGE);
    },
    onPanResponderRelease: (_e, g) => {
      const p = press.current;
      if (p && !p.gizmo && Math.abs(g.dx) < 6 && Math.abs(g.dy) < 6) {
        const id = pickMarker(p.x, p.y);
        if (id >= 0) live.current.onSelect?.(id);
      }
      press.current = null; pinch.current = null; drag.current = null;
    },
    onPanResponderTerminate: () => { press.current = null; pinch.current = null; drag.current = null; },
  }), []);

  useEffect(() => {
    const el = wrap.current as unknown as HTMLElement | null;
    if (!el || typeof el.addEventListener !== 'function') return;
    const onWheel = (e: WheelEvent) => {
      orbit.current.dist = clamp(orbit.current.dist * (1 + e.deltaY * WHEEL_GAIN), ...DIST_RANGE);
      e.preventDefault();
    };
    el.addEventListener('wheel', onWheel, { passive: false });
    return () => el.removeEventListener('wheel', onWheel);
  }, []);

  const selRow = rows.find((r) => r.id === selectedId && r.enabled) ?? null;

  return (
    <View ref={wrap}
      onLayout={(e) => { size.current = { w: e.nativeEvent.layout.width, h: e.nativeEvent.layout.height }; }}
      style={{ height, borderWidth: 1, borderColor: c.line, borderRadius: radius.md,
               overflow: 'hidden', backgroundColor: c.bg }}>
      <GlFallback fallback={<View style={{ flex: 1, alignItems: 'center', justifyContent: 'center' }}><Text style={{ color: c.dim, fontSize: 11 }}>{t('3D 미리보기 불가 (WebGL)')}</Text></View>}>
        <Canvas frameloop="always" camera={{ position: [0.8, 0.45, 0.8], fov: 42 }}>
          <ambientLight intensity={0.9} />
          <directionalLight position={[2, 3, 2]} intensity={0.8} />
          <CameraRig orbit={orbit} camRef={cam} />
          <gridHelper args={[1.4, 14, '#3a4654', '#2a3646']} position={[0, -0.18, 0]} />
          <RobotGhost />
          <Axis rot={[0, 0, -Math.PI / 2]} color="#e8443b" />
          <Axis rot={[-Math.PI / 2, 0, 0]} color="#4caf50" />
          <Axis rot={[0, 0, 0]} color="#4a9fe0" />
          {mv.boxes.map((b) => {
            const r = b.slot ? rows.find((x) => x.name === b.slot) : null;
            const sel = !!r && r.id === selectedId;
            const cad = boxCad[b.key === 'pc' || b.key === 'hub' ? b.key : 'comm'];
            return cad
              ? <SensorMarker key={b.slot ?? 'base'} tf={[[1, 0, 0, STACK_X], [0, 1, 0, 0], [0, 0, 1, b.z0 - drawDrop(mv.boxes)], [0, 0, 0, 1]]} obj={cad} rot={NO_ROT} selected={sel} />
              : <ModuleBox key={b.slot ?? 'base'} b={b} at={[STACK_X, 0, b.z0 - drawDrop(mv.boxes) + b.h / 2]} selected={sel} />;
          })}
          {estop && <SensorMarker tf={estopTf} obj={estop} rot={NO_ROT} selected={false} />}
          {rows.filter((r) => r.enabled && !mv.boxes.some((b) => b.slot === r.name)).map((r) => {
            const tint = r.id === selectedId ? SEL : r.isCustom ? '#f2c94c' : '#4a9fe0';
            const key = MESH_FOR[r.name];
            const cage = key === 'mid360' ? midCage : key === 'ptz' ? ptzCad : undefined;
            const obj = cage ?? (key ? att[key] : undefined);
            const tf = obj ? mountPose(r, mv, !!cage) : null;
            if (!obj || !tf) return <SlotMarker key={r.id} p={r} box={r.isCustom} color={tint} />;
            return key === 'ptz' && cage
              ? <SensorMarker key={r.id} tf={tf} obj={cage} rot={NO_ROT} selected={r.id === selectedId} />
              : key === 'ptz'
              ? <PtzMarker key={r.id} tf={tf} obj={obj} selected={r.id === selectedId} />
              : <SensorMarker key={r.id} tf={tf} obj={obj}
                              rot={cage ? NO_ROT : key === 'mid360' ? MID360_SPIN[r.name] : SENSOR_ROT[key]}
                              part={key === 'ouster' ? ousterCage : undefined}
                              selected={r.id === selectedId} />;
          })}
          {selRow && <Gizmo p={selRow} />}
          {total && <TotalComMarker p={total} />}
        </Canvas>
      </GlFallback>
      <View {...pan.panHandlers} style={{ position: 'absolute', inset: 0 as any }} />
      <View pointerEvents="none" style={{ position: 'absolute', left: 8, bottom: 6, right: 8, flexDirection: 'row', flexWrap: 'wrap', gap: 8 }}>
        <Text style={{ color: '#4a9fe0', fontSize: 9 }}>■ {t('고정')}</Text>
        <Text style={{ color: '#f2c94c', fontSize: 9 }}>■ {t('커스텀')}</Text>
        <Text style={{ color: '#a855c7', fontSize: 9 }}>● {t('무게중심')}</Text>
      </View>
    </View>
  );
}

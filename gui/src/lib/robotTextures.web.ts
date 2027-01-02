import { useEffect, useState } from 'react';
import { Asset } from 'expo-asset';
import { TextureLoader, SRGBColorSpace, type Texture } from 'three';

export type RobotTexKey = 'trunk' | 'hip' | 'thigh' | 'calf' | 'calfWheel' | 'wheel';
export type RobotTextures = Record<RobotTexKey, Texture>;

const MODULES: Record<RobotTexKey, number> = {
  trunk: require('@/assets/models/rbq/trunk_skin.png'),
  hip: require('@/assets/models/rbq/hip_skin.png'),
  thigh: require('@/assets/models/rbq/thigh_skin.png'),
  calf: require('@/assets/models/rbq/calf_skin.png'),
  calfWheel: require('@/assets/models/rbq/calf_wheel_skin.png'),
  wheel: require('@/assets/models/rbq/wheel_skin.png'),
};

let cache: RobotTextures | null = null;
let inflight: Promise<RobotTextures> | null = null;

async function loadOne(key: RobotTexKey): Promise<Texture> {
  const asset = Asset.fromModule(MODULES[key]);
  await asset.downloadAsync();
  const loader = new TextureLoader();
  const tex: Texture = await new Promise((ok, rej) =>
    loader.load(asset.localUri ?? asset.uri, ok, undefined, rej),
  );
  tex.colorSpace = SRGBColorSpace;
  tex.flipY = false;
  tex.needsUpdate = true;
  return tex;
}

export async function loadRobotTextures(): Promise<RobotTextures> {
  if (cache) return cache;
  if (inflight) return inflight;
  inflight = (async () => {
    const keys = Object.keys(MODULES) as RobotTexKey[];
    const all = await Promise.all(keys.map(loadOne));
    cache = Object.fromEntries(keys.map((k, i) => [k, all[i]])) as RobotTextures;
    return cache;
  })();
  return inflight;
}

export function useRobotTextures(): RobotTextures | null {
  const [tex, setTex] = useState<RobotTextures | null>(cache);
  useEffect(() => {
    if (tex) return;
    let alive = true;
    loadRobotTextures()
      .then((t) => alive && setTex(t))
      .catch((e) => console.warn('[robotTextures.web] load 실패:', e?.message ?? String(e)));
    return () => {
      alive = false;
    };
  }, [tex]);
  return tex;
}

import { cacheDirectory, documentDirectory, moveAsync, readDirectoryAsync } from 'expo-file-system/legacy';
import { Platform } from 'react-native';

export const PKG_DIR = Platform.OS === 'ios' ? cacheDirectory : documentDirectory;

const KEPT = /^(RBQ-.+\.(tar\.gz|zip)|core-.+\.rbq|option-.+\.rbo)(\.(id|sha256|sig|part|part\.src))?$/;

let moving: Promise<void> | null = null;
export function moveOldPackages(): Promise<void> {
  moving ??= (async () => {
    if (!cacheDirectory || !PKG_DIR || cacheDirectory === PKG_DIR) return;
    const all = await readDirectoryAsync(cacheDirectory).catch((): string[] => []);
    for (const n of all.filter((x) => KEPT.test(x))) {
      await moveAsync({ from: `${cacheDirectory}${n}`, to: `${PKG_DIR}${n}` }).catch(() => {});
    }
  })();
  return moving;
}

import { useHasPhysicalGamepad, useGamepad, resolveHasPhysicalGamepad } from '@/store/gamepad';
import { pickInputMode, keyboardDrive, isPcEnvironment } from '@/lib/keyboard/mode';
import { getSteamOSCached, getDeckGamingCached } from '@/lib/platformInfo';
import { useSettings } from '@/store/settings';

export function useInputMode(): 'gamepad' | 'touch' {
  return pickInputMode(useHasPhysicalGamepad());
}

export function getInputModeNow(): 'gamepad' | 'touch' {
  const { gpUiMode } = useSettings.getState();
  return pickInputMode(resolveHasPhysicalGamepad(useGamepad.getState().devices.length, gpUiMode, getDeckGamingCached()));
}

let controlScreen = false;
export const setControlScreenActive = (on: boolean) => setScreen(() => { controlScreen = on; });

let routeScreen = false;
export const setDriveRouteActive = (on: boolean) => setScreen(() => { routeScreen = on; });

let moduleDrive = false;
export const setModulePadDrive = (on: boolean) => setScreen(() => { moduleDrive = on; });

let menuOpen = false;
export const setMenuOpen = (on: boolean) => setScreen(() => { menuOpen = on; });

export const getPadDriveNow = () => !menuOpen && (controlScreen || routeScreen || moduleDrive);
const padDriveCbs = new Set<(on: boolean) => void>();
export function onPadDriveChange(cb: (on: boolean) => void): () => void {
  padDriveCbs.add(cb);
  return () => { padDriveCbs.delete(cb); };
}
function setScreen(apply: () => void) {
  const before = getPadDriveNow();
  apply();
  const now = getPadDriveNow();
  if (now !== before) padDriveCbs.forEach((cb) => cb(now));
}

export function getKeyboardDriveNow(): boolean {
  if (!controlScreen || menuOpen) return false;
  const hasGamepad = resolveHasPhysicalGamepad(useGamepad.getState().devices.length, 'auto', getDeckGamingCached());
  return keyboardDrive(hasGamepad, isPcEnvironment(getSteamOSCached()));
}


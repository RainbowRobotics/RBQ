import { create } from 'zustand';
import type { RobotState } from '@/lib/robotState';
import type { SensorState } from '@/lib/sensorState';
import type { RobotAuthState, RobotFeatures } from '@/lib/rest';
import type { DeviceStatus } from '@/lib/robotState';
import { useTelemetry } from './telemetry';

const DEV = { LIDAR: 14, PTZ: 15, CCTV: 34, THERMAL: 35 } as const;

export type Capabilities = {
  hasArm: boolean;
  hasCctv: boolean;
  hasThermal: boolean;
  hasPtz: boolean;
  hasCamera: boolean;
  hasIr: boolean;
  hasDepth: boolean;
  hasProjector: boolean;
  online: boolean;
  visionOnline: boolean;
};

const NONE: Capabilities = {
  hasArm: false, hasCctv: false, hasThermal: false, hasPtz: false,
  hasCamera: false, hasIr: false, hasDepth: false, hasProjector: false,
  online: false, visionOnline: false,
};

export function deriveCapabilities(
  robot?: RobotState, sensors?: SensorState[], devices?: DeviceStatus[],
): Capabilities {
  const a = robot?.attached;
  return {
    hasArm: !!a?.arm,
    hasCctv: !!devices?.[DEV.CCTV]?.connected,
    hasThermal: !!devices?.[DEV.THERMAL]?.connected,
    hasPtz: !!devices?.[DEV.PTZ]?.connected,
    hasCamera: !!sensors?.some((s) => s.rgb),
    hasIr: !!sensors?.some((s) => s.ir),
    hasDepth: !!sensors?.some((s) => s.depth),
    hasProjector: !!sensors?.some((s) => s.projector),
    online: !!robot,
    visionOnline: !!sensors,
  };
}

export const useHasArm = () => useTelemetry((s) => !!s.robot?.attached.arm);
export const useHasCctv = () => useTelemetry((s) => !!s.devices?.[DEV.CCTV]?.connected);
export const useHasThermal = () => useTelemetry((s) => !!s.devices?.[DEV.THERMAL]?.connected);
export const useHasPtz = () => useTelemetry((s) => !!s.devices?.[DEV.PTZ]?.connected);
export const hasPtzNow = () => !!useTelemetry.getState().devices?.[DEV.PTZ]?.connected;
export const hasCctvNow = () => !!useTelemetry.getState().devices?.[DEV.CCTV]?.connected;
export const useHasLidar = () => useTelemetry((s) => !!s.devices?.[DEV.LIDAR]?.connected);
export const useTelemetryOnline = () => useTelemetry((s) => !!s.robot);
export const useHasCamera = () => useTelemetry((s) => !!s.sensors?.some((x) => x.rgb));
export const useHasIr = () => useTelemetry((s) => !!s.sensors?.some((x) => x.ir));
export const useHasDepth = () => useTelemetry((s) => !!s.sensors?.some((x) => x.depth));
export const useHasProjector = () => useTelemetry((s) => !!s.sensors?.some((x) => x.projector));
export const useVisionOnline = () => useTelemetry((s) => !!s.sensors);

type FeatureStore = {
  features: RobotFeatures | null;
  auth: RobotAuthState | null;
  authWarnClosed: boolean;
  setFeatures: (f: RobotFeatures) => void;
  setAuth: (a: RobotAuthState | null) => void;
  closeAuthWarn: () => void;
  clearFeatures: () => void;
};
export const useFeatures = create<FeatureStore>((set) => ({
  features: null,
  auth: null,
  authWarnClosed: false,
  setFeatures: (f) => set({ features: f }),
  setAuth: (a) => set({ auth: a }),
  closeAuthWarn: () => set({ authWarnClosed: true }),
  clearFeatures: () => set({ features: null, auth: null, authWarnClosed: false }),
}));

export const useFeatureWheel = () => useFeatures((s) => !!s.features?.wheel);

export const useFeatureCanFd = () => useFeatures((s) => !!s.features?.can_fd);

export const useFeatureBottomLed = () => useFeatures((s) => !!s.features?.can_fd && s.features?.bottom_led !== false);

export const useFeatureFwUpdate = () => useFeatures((s) => !!s.features?.fw_update);

const heightAdjustOk = (s: FeatureStore) => s.features?.height_adjust !== false;
export const useFeatureHeightAdjust = () => useFeatures(heightAdjustOk);
export const heightAdjustNow = () => heightAdjustOk(useFeatures.getState());

export const armGripHoldNow = () => useFeatures.getState().features?.arm_grip_hold === true;

export const useFeatureArm = (): 'rb1' | 'rba1' | 'lims_ex' =>
  useFeatures((s) => (s.features?.arm as 'rb1' | 'rba1' | 'lims_ex' | undefined) ?? 'rb1');

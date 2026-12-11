import { create } from 'zustand';
import { bindRobotCache } from '@/store/robotSettings';
import type { PtzPreset } from '@/lib/ptzPanel';

type DeviceToggles = {
  cctvZoom: number;
  ptzZoom: number;
  ptzPresets: PtzPreset[];
  ptzFaceTemp: boolean;
  slamFollow: boolean;
  slamView: '2d' | '3d';
  doorHandleType: number;
  doorHingeSide: number;
  doorOpenType: number;
};

export const useDeviceToggles = create<DeviceToggles>(() => ({
  cctvZoom: 1, ptzZoom: 1, ptzPresets: [], ptzFaceTemp: false, slamFollow: false, slamView: '3d',
  doorHandleType: 0, doorHingeSide: 0, doorOpenType: 0,
}));

bindRobotCache(useDeviceToggles, [
  'cctvZoom', 'ptzZoom', 'ptzPresets', 'slamFollow', 'slamView',
  'doorHandleType', 'doorHingeSide', 'doorOpenType',
], 'device');

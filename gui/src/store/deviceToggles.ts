import { create } from 'zustand';
import { bindRobotCache } from '@/store/robotSettings';
import type { PtzPreset } from '@/lib/ptzPanel';
import { PATROL_DWELL_DEFAULT } from '@/lib/ptzPatrol';

type DeviceToggles = {
  cctvZoom: number;
  ptzZoom: number;
  ptzPresets: PtzPreset[];
  ptzPatrolDwell: number;
  ptzFaceTemp: boolean;
  slamFollow: boolean;
  slamView: '2d' | '3d';
  doorHandleType: number;
  doorHingeSide: number;
  doorOpenType: number;
};

export const useDeviceToggles = create<DeviceToggles>(() => ({
  cctvZoom: 1, ptzZoom: 1, ptzPresets: [], ptzPatrolDwell: PATROL_DWELL_DEFAULT, ptzFaceTemp: false, slamFollow: false, slamView: '3d',
  doorHandleType: 0, doorHingeSide: 0, doorOpenType: 0,
}));

bindRobotCache(useDeviceToggles, [
  'cctvZoom', 'ptzZoom', 'ptzPresets', 'ptzPatrolDwell', 'slamFollow', 'slamView',
  'doorHandleType', 'doorHingeSide', 'doorOpenType',
], 'device');

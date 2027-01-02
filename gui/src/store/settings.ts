import { useEffect, useState } from 'react';
import { create } from 'zustand';
import { persist, createJSONStorage } from 'zustand/middleware';
import { EE_SPEED_DEFAULTS, eeSpeedPercent } from '@/lib/armEeSpeed';
import type { EeFeedbackStyle } from '@/lib/armEeFeedback';
import { nextKeymap } from '@/lib/accessKeymap';
import { JOY_DEFAULTS, joyDefaults } from '@/lib/joystickDefaults';
import { fileBackedStorage } from '@/lib/fileKv';
import { connection } from '@/lib/connection';
import { getDemoBaseLevel } from '@/lib/demoFlag';
import { persistedSettingKeys } from '@/modules/registry';

type SettingsStore = {
  walk: { body_height: number; max_speed: number; foot_height: number };
  setWalk: (k: 'body_height' | 'max_speed' | 'foot_height', v: number) => void;
  commitWalk: (key?: 'body_height' | 'max_speed' | 'foot_height') => void;

  bodyTilt: number;
  setBodyTilt: (deg: number) => void;
  commitBodyTilt: () => void;

  sensitivity: number;
  deadzone: number;
  resetJoystick: () => void;
  armEeScale: number;
  setArmEeScale: (v:number) => void;
  armEeFeedback: EeFeedbackStyle;
  setArmEeFeedback: (v:EeFeedbackStyle) => void;
  armEeMoveSpeed: number;
  armEeRotateSpeed: number;
  setArmEeSpeed: (kind:'move'|'rotate',value:number) => void;
  wakeLock: boolean;
  setSensitivity: (v: number) => void;
  setDeadzone: (v: number) => void;
  setWakeLock: (v: boolean) => void;

  accessLevel: 1 | 2 | 3 | 4;
  nickname: string;
  setNickname: (v: string) => void;
  setAccessLevel: (v: 1 | 2 | 3 | 4) => void;
  codeLevel: 1 | 2 | 3 | 4;
  grantLevel: 1 | 2 | 3 | 4;
  setCodeLevel: (v: 1 | 2 | 3 | 4) => void;
  setGrantLevel: (v: 1 | 2 | 3 | 4) => void;


  gyroWidgetEnabled: boolean;
  cardsOpen: { left: boolean; right: boolean };
  setCardOpen: (side: 'left' | 'right', open: boolean) => void;
  setGyroWidgetEnabled: (v: boolean) => void;

  robotVersion: string;
  setRobotVersion: (v: string) => void;

  aiMotions: boolean;
  setAiMotions: (v: boolean) => void;
  videoAppEnabled: boolean;
  setVideoAppEnabled: (v: boolean) => void;
  gamepadType: number;
  setGamepadType: (v: number) => void;
  slamVersion: number;
  setSlamVersion: (v: number) => void;
  batteryLowBeep: boolean;
  setBatteryLowBeep: (v: boolean) => void;
  obstacleBeep: boolean;
  setObstacleBeep: (v: boolean) => void;
  walkieEnabled: boolean;
  setWalkieEnabled: (v: boolean) => void;

  visionWalkEnabled: boolean;
  setVisionWalkEnabled: (v: boolean) => void;

  obsAvoidEnabled: boolean;
  setObsAvoidEnabled: (v: boolean) => void;
  obsAvoidMargin: number;
  setObsAvoidMargin: (v: number) => void;
  mapGenOn: boolean;
  setMapGenOn: (v: boolean) => void;
  mapGenShowCamFront: boolean;
  mapGenShowCamRear: boolean;
  mapGenShow3d: boolean;
  mapGenShow2d: boolean;
  setMapGenShow: (k: 'camFront' | 'camRear' | '3d' | '2d', v: boolean) => void;
  obsAvoidMode: 'avoid' | 'stop';
  setObsAvoidMode: (v: 'avoid' | 'stop') => void;
  obsAvoidRange: number;
  setObsAvoidRange: (v: number) => void;
  obsHeightAdjust: boolean;
  setObsHeightAdjust: (v: boolean) => void;
  obsHeightMargin: number;
  setObsHeightMargin: (v: number) => void;

  animationEnabled: boolean;
  setAnimationEnabled: (v: boolean) => void;

  virtualJoystick: boolean;
  setVirtualJoystick: (v: boolean) => void;

  gpSensitivity: number;
  gpDeadzone: number;
  gpAllButtons: boolean;
  gpOneStick: boolean;
  gpCruise: boolean;
  gpPublishHz: number;
  speedHud: boolean;
  uiZoom: number | null;
  autoUpdate: boolean;
  autoUpdateSkip: { robot?: string; app?: string };
  otaSystems: Record<string, string>;
  gpUiMode: 'auto' | 'virtual' | 'gamepad';
  setGpSensitivity: (v: number) => void;
  setGpDeadzone: (v: number) => void;
  setGpAllButtons: (v: boolean) => void;
  setGpOneStick: (v: boolean) => void;
  setSpeedHud: (v: boolean) => void;
  setUiZoom: (v: number | null) => void;
  setAutoUpdate: (v: boolean) => void;
  skipAutoUpdate: (kind: 'robot' | 'app', version: string) => void;
  rememberOtaSystem: (ip: string, system: string) => void;
  setGpUiMode: (v: 'auto' | 'virtual' | 'gamepad') => void;
  setGpCruise: (v: boolean) => void;
  setGpPublishHz: (v: number) => void;

  audio: { robotSpk: number; robotMic: number; appVol: number };
  setAudio: (k: 'robotSpk' | 'robotMic' | 'appVol', v: number) => void;

  lowConnWarnEnabled: boolean;
  lowConnThreshold: number;
  setLowConnWarnEnabled: (v: boolean) => void;
  setLowConnThreshold: (v: number) => void;

  notifyBeep: boolean;
  setNotifyBeep: (v: boolean) => void;

  gcsMicGain: number;
  setGcsMicGain: (v: number) => void;

  webrtcToken: string;
  setWebrtcToken: (v: string) => void;

  connProfile: 'lo' | 'lan' | 'wan';
  lanIp: string;
  wanIp: string;
  setConnProfile: (v: 'lo' | 'lan' | 'wan') => void;
  setLanIp: (v: string) => void;
  setWanIp: (v: string) => void;

  gcsSpeakerId: string;
  gcsMicId: string;
  setGcsSpeakerId: (v: string) => void;
  setGcsMicId: (v: string) => void;

  panelCollapsed: Record<string, boolean>;
  ptzBarPos: { x: number; y: number } | null;
  setPtzBarPos: (v: { x: number; y: number } | null) => void;
  ptzHintSeen: number;
  ptzEventBeep: boolean;
  setPtzEventBeep: (v: boolean) => void;
  bumpPtzHint: () => void;
  togglePanelCollapsed: (k: string) => void;
};

export const NEUTRAL_BODY_H = (0.25 / 0.35) * 100;

export const useSettings = create<SettingsStore>()(
  persist(
    (set, get) => ({
  walk: { body_height: NEUTRAL_BODY_H, max_speed: 25, foot_height: 50 },
  setWalk: (k, v) => set((s) => ({ walk: { ...s.walk, [k]: Math.round(v) } })),
  commitWalk: (key) => key === 'max_speed'
    ? connection.putWalkSpeed(get().walk.max_speed)
    : connection.putBodyTilt(get().bodyTilt, get().walk, key === 'body_height' ? ['body_height'] : ['max_speed', 'body_height']),

  bodyTilt: 0,
  setBodyTilt: (deg) => set({ bodyTilt: Math.max(-25, Math.min(25, deg)) }),
  commitBodyTilt: () => connection.putBodyTilt(get().bodyTilt, get().walk, ['body_tilt']),

  ...JOY_DEFAULTS,
  resetJoystick: () => set((s) => joyDefaults(s.accessLevel)),
  armEeMoveSpeed: EE_SPEED_DEFAULTS.move,
  armEeRotateSpeed: EE_SPEED_DEFAULTS.rotate,
  setArmEeSpeed: (kind,value) => {if(Number.isFinite(value))set(kind==='move'?{armEeMoveSpeed:eeSpeedPercent(value,EE_SPEED_DEFAULTS.move)}:{armEeRotateSpeed:eeSpeedPercent(value,EE_SPEED_DEFAULTS.rotate)});},
  armEeScale: 140,
  armEeFeedback: 'both',
  setArmEeFeedback: (v) => {if(['glow','touch','ribbon','both'].includes(v))set({armEeFeedback:v});},
  setArmEeScale: (v) => { if(Number.isFinite(v))set({armEeScale:Math.max(100,Math.min(200,Math.round(v)))}); },
  wakeLock: true,
  setSensitivity: (v) => set({ sensitivity: Math.round(v) }),
  setDeadzone: (v) => set({ deadzone: Math.round(v) }),
  setWakeLock: (v) => set({ wakeLock: v }),

  accessLevel: 1,
  setAccessLevel: (v) =>
    set((s) => ({ accessLevel: v, gpAllButtons: nextKeymap(s.accessLevel, v, s.gpAllButtons) })),
  codeLevel: 1,
  grantLevel: 1,
  setCodeLevel: (v) => set((s) => { const lv = Math.max(v, s.grantLevel) as 1 | 2 | 3 | 4;
    return { codeLevel: v, accessLevel: lv, gpAllButtons: nextKeymap(s.accessLevel, lv, s.gpAllButtons) }; }),
  setGrantLevel: (v) => set((s) => { const lv = Math.max(s.codeLevel, v) as 1 | 2 | 3 | 4;
    return { grantLevel: v, accessLevel: lv, gpAllButtons: nextKeymap(s.accessLevel, lv, s.gpAllButtons) }; }),
  nickname: '',
  setNickname: (v) => set({ nickname: v.trim() }),


  cardsOpen: { left: true, right: true },
  setCardOpen: (side, open) => set((s) => ({ cardsOpen: { ...s.cardsOpen, [side]: open } })),
  gyroWidgetEnabled: true,
  setGyroWidgetEnabled: (v) => set({ gyroWidgetEnabled: v }),

  robotVersion: 'none',
  setRobotVersion: (v) => set({ robotVersion: v }),

  aiMotions: false,
  setAiMotions: (v) => set({ aiMotions: v }),
  videoAppEnabled: true,
  setVideoAppEnabled: (v) => set({ videoAppEnabled: v }),
  gamepadType: 1,
  setGamepadType: (v) => set({ gamepadType: v }),
  slamVersion: 0,
  setSlamVersion: (v) => set({ slamVersion: v }),
  batteryLowBeep: false,
  setBatteryLowBeep: (v) => set({ batteryLowBeep: v }),
  obstacleBeep: false,
  setObstacleBeep: (v) => set({ obstacleBeep: v }),
  walkieEnabled: true,
  visionWalkEnabled: true,
  setVisionWalkEnabled: (v) => set({ visionWalkEnabled: v }),

  obsAvoidEnabled: false,
  setObsAvoidEnabled: (v) => set({ obsAvoidEnabled: v }),
  obsAvoidMargin: 0.12,
  setObsAvoidMargin: (v) => set({ obsAvoidMargin: Math.max(0.12, Math.min(0.5, v)) }),
  mapGenOn: false,
  setMapGenOn: (v) => set({ mapGenOn: v }),
  mapGenShowCamFront: true,
  mapGenShowCamRear: false,
  mapGenShow3d: true,
  mapGenShow2d: false,
  setMapGenShow: (k, v) => set({
    mapGenShowCamFront: k === 'camFront' ? v : get().mapGenShowCamFront,
    mapGenShowCamRear: k === 'camRear' ? v : get().mapGenShowCamRear,
    mapGenShow3d: k === '3d' ? v : get().mapGenShow3d,
    mapGenShow2d: k === '2d' ? v : get().mapGenShow2d,
  }),
  obsAvoidMode: 'avoid',
  setObsAvoidMode: (v) => set({ obsAvoidMode: v }),
  obsAvoidRange: 0.5,
  setObsAvoidRange: (v) => set({ obsAvoidRange: Math.max(0.5, Math.min(1.0, v)) }),
  obsHeightAdjust: false,
  setObsHeightAdjust: (v) => set({ obsHeightAdjust: v }),
  obsHeightMargin: 0.08,
  setObsHeightMargin: (v) => set({ obsHeightMargin: Math.max(0.05, Math.min(0.12, v)) }),
  animationEnabled: false,
  setAnimationEnabled: (v) => set({ animationEnabled: v }),
  setWalkieEnabled: (v) => set({ walkieEnabled: v }),
  virtualJoystick: true,
  setVirtualJoystick: (v) => set({ virtualJoystick: v }),

  setGpSensitivity: (v) => set({ gpSensitivity: Math.round(v) }),
  setGpDeadzone: (v) => set({ gpDeadzone: Math.round(v) }),
  setGpAllButtons: (v) => set({ gpAllButtons: v }),
  setGpOneStick: (v) => set({ gpOneStick: v }),
  speedHud: true,
  setSpeedHud: (v) => set({ speedHud: v }),
  uiZoom: null,
  setUiZoom: (v) => set({ uiZoom: v }),
  autoUpdate: false,
  autoUpdateSkip: {},
  setAutoUpdate: (v) => set({ autoUpdate: v }),
  skipAutoUpdate: (kind, version) => set((s) => ({ autoUpdateSkip: { ...s.autoUpdateSkip, [kind]: version } })),
  otaSystems: {},
  rememberOtaSystem: (ip, system) => set((s) => (s.otaSystems[ip] === system ? s
    : { otaSystems: { ...s.otaSystems, [ip]: system } })),
  setGpUiMode: (v) => set({ gpUiMode: v }),
  setGpCruise: (v) => set({ gpCruise: v }),
  setGpPublishHz: (v) => set({ gpPublishHz: Math.round(v) }),

  audio: { robotSpk: 80, robotMic: 70, appVol: 65 },
  setAudio: (k, v) => set((s) => ({ audio: { ...s.audio, [k]: Math.round(v) } })),

  lowConnWarnEnabled: true,
  lowConnThreshold: 20,
  setLowConnWarnEnabled: (v) => set({ lowConnWarnEnabled: v }),
  setLowConnThreshold: (v) => set({ lowConnThreshold: Math.max(0, Math.min(100, Math.round(v))) }),

  notifyBeep: false,
  setNotifyBeep: (v) => set({ notifyBeep: v }),

  gcsMicGain: 100,
  setGcsMicGain: (v) => set({ gcsMicGain: Math.max(0, Math.min(100, Math.round(v))) }),

  webrtcToken: '',
  setWebrtcToken: (v) => set({ webrtcToken: v }),

  connProfile: 'lan',
  lanIp: '',
  wanIp: '',
  setConnProfile: (v) => set({ connProfile: v }),
  setLanIp: (v) => set({ lanIp: v }),
  setWanIp: (v) => set({ wanIp: v }),

  gcsSpeakerId: '',
  gcsMicId: '',
  setGcsSpeakerId: (v) => set({ gcsSpeakerId: v }),
  setGcsMicId: (v) => set({ gcsMicId: v }),

  panelCollapsed: {},
  ptzBarPos: null,
  setPtzBarPos: (v) => set({ ptzBarPos: v }),
  ptzHintSeen: 0,
  ptzEventBeep: false,
  setPtzEventBeep: (v) => set({ ptzEventBeep: v }),
  bumpPtzHint: () => set((s) => ({ ptzHintSeen: s.ptzHintSeen + 1 })),
  togglePanelCollapsed: (k) => set((s) => ({ panelCollapsed: { ...s.panelCollapsed, [k]: !s.panelCollapsed[k] } })),
    }),
    {
      name: 'rbq-settings',
      storage: createJSONStorage(() => fileBackedStorage),
      version: 2,
      migrate: (persisted: any, ver: number) => {
        if (ver < 1 && persisted?.walk?.body_height === 50) {
          persisted.walk.body_height = NEUTRAL_BODY_H;
        }
        if (ver < 2 && persisted && persisted.codeLevel == null) persisted.codeLevel = Math.min(3, Number(persisted.accessLevel) || 1);
        return persisted;
      },
      partialize: (s) => ({
        walk: { ...s.walk, max_speed: 25 }, bodyTilt: s.bodyTilt,
        sensitivity: s.sensitivity, deadzone: s.deadzone, wakeLock: s.wakeLock, cardsOpen: s.cardsOpen,
        accessLevel: getDemoBaseLevel() ?? s.accessLevel,
        codeLevel: s.codeLevel,
        nickname: s.nickname,
        gyroWidgetEnabled: s.gyroWidgetEnabled,
        aiMotions: s.aiMotions, videoAppEnabled: s.videoAppEnabled, gamepadType: s.gamepadType,
        slamVersion: s.slamVersion, batteryLowBeep: s.batteryLowBeep, obstacleBeep: s.obstacleBeep,
        walkieEnabled: s.walkieEnabled, visionWalkEnabled: s.visionWalkEnabled,
        obsAvoidMargin: s.obsAvoidMargin, obsHeightMargin: s.obsHeightMargin,
        mapGenShowCamFront: s.mapGenShowCamFront, mapGenShowCamRear: s.mapGenShowCamRear,
        mapGenShow3d: s.mapGenShow3d, mapGenShow2d: s.mapGenShow2d,
        obsAvoidMode: s.obsAvoidMode, obsAvoidRange: s.obsAvoidRange, obsHeightAdjust: s.obsHeightAdjust,
        animationEnabled: s.animationEnabled,
        virtualJoystick: s.virtualJoystick,
        gpSensitivity: s.gpSensitivity, gpDeadzone: s.gpDeadzone,
        gpAllButtons: s.gpAllButtons, gpOneStick: s.gpOneStick, speedHud: s.speedHud, gpUiMode: s.gpUiMode, gpCruise: s.gpCruise, gpPublishHz: s.gpPublishHz,
        uiZoom: s.uiZoom,
        autoUpdate: s.autoUpdate, autoUpdateSkip: s.autoUpdateSkip, otaSystems: s.otaSystems,
        armEeMoveSpeed:s.armEeMoveSpeed, armEeRotateSpeed:s.armEeRotateSpeed, armEeScale:s.armEeScale, armEeFeedback:s.armEeFeedback,
        audio: s.audio,
        lowConnWarnEnabled: s.lowConnWarnEnabled, lowConnThreshold: s.lowConnThreshold,
        notifyBeep: s.notifyBeep, gcsMicGain: s.gcsMicGain,
        webrtcToken: s.webrtcToken,
        connProfile: s.connProfile, lanIp: s.lanIp, wanIp: s.wanIp,
        gcsSpeakerId: s.gcsSpeakerId, gcsMicId: s.gcsMicId,
        panelCollapsed: s.panelCollapsed, ptzBarPos: s.ptzBarPos, ptzHintSeen: s.ptzHintSeen, ptzEventBeep: s.ptzEventBeep,
        ...Object.fromEntries(persistedSettingKeys.map((k) => [k, (s as unknown as Record<string, unknown>)[k]])),
      }),
    },
  ),
);

export function useModuleSetting<T>(key: string, def: T): T {
  return useSettings((s) => ((s as unknown as Record<string, unknown>)[key] as T | undefined) ?? def);
}
export function setModuleSetting(key: string, v: unknown) {
  useSettings.setState({ [key]: v } as Partial<SettingsStore>);
}

export const useDevMode = () => useSettings((s) => s.accessLevel >= 2);
export const useAccessLevel = () => useSettings((s) => s.accessLevel);

const HYDRATE_TIMEOUT_MS = 3000;

export function useSettingsHydrated() {
  const [hydrated, setHydrated] = useState(useSettings.persist.hasHydrated());
  useEffect(() => {
    if (useSettings.persist.hasHydrated()) { setHydrated(true); return; }
    const off = useSettings.persist.onFinishHydration(() => setHydrated(true));
    const timer = setTimeout(() => setHydrated(true), HYDRATE_TIMEOUT_MS);
    return () => { off(); clearTimeout(timer); };
  }, []);
  return hydrated;
}

import { cctvDayNightHandlers } from '@/modules/registry';
import { actions } from './rest';
import { PROGRAM, PDU_PORT, buildRequest } from './robotState';
import { sendUserCommand } from './userCommand';
import { visionRequestViaDc } from './commandBus';
import { VISION_REQ } from './sensorState';
import { simEngine } from '@/lib/simEngine';
import { isDemo } from '@/lib/demoFlag';
import { osdTitleInts, imageInts, maskReq, type DetectKey } from '@/lib/ptzPanel';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';
import { notify } from '@/components/DoneToast';
import { hasCctvNow } from '@/store/capability';
import { useTelemetry } from '@/store/telemetry';

const REQ_ID = {
  PTZ_PAN_TILT_ZOOM_PERCENTAGE: 12001,
  PTZ_PAN_TILT_RAD_ZOOM_X: 12002,
  PTZ_PAN_TILT_ZOOM_VELOCITY_DEG: 12006,
  PTZ_ZOOM_X: 12009,
  PTZ_AIM_NORMALIZED: 12013,
  PTZ_FOCUS: 12014,
  PTZ_DIGITAL_ZOOM: 12015,
  PTZ_OSD: 12016,
  PTZ_LENS_RESET: 12017,
  PTZ_SNAPSHOT: 12018,
  PTZ_TRACK: 12021,
  PTZ_EVENT_ACTION: 12020,
  PTZ_IMAGE: 12019,
  STREAMER_ZOOM_CCTV: 1020,
  STREAMER_PTZ_FACE_TEMP: 1030,
} as const;

const DAEMON_SERIAL_MSG = 601;

function buildGeneralRequest(
  requestID: number,
  c?: { ints?: number[]; floats?: number[]; bools?: boolean[] },
): Uint8Array {
  const buf = new ArrayBuffer(144);
  const dv = new DataView(buf);
  dv.setInt32(32, requestID, true);
  dv.setUint8(37, 10);
  (c?.bools ?? []).forEach((v, i) => dv.setUint8(38 + i, v ? 1 : 0));
  (c?.ints ?? []).forEach((v, i) => dv.setInt32(60 + i * 4, v, true));
  (c?.floats ?? []).forEach((v, i) => dv.setFloat32(100 + i * 4, v, true));
  dv.setUint8(140, 2);
  dv.setUint8(141, 128);
  dv.setUint8(142, 127);
  return new Uint8Array(buf);
}

export function buildVisionRequest(
  requestID: number,
  c?: { ints?: number[]; floats?: number[]; bools?: boolean[] },
): Uint8Array {
  const buf = new ArrayBuffer(120);
  const dv = new DataView(buf);
  dv.setUint8(0, 255);
  dv.setUint8(1, 254);
  dv.setUint8(2, 2);
  dv.setInt32(4, requestID, true);
  dv.setUint32(8, 1, true);
  (c?.bools ?? []).forEach((v, i) => dv.setUint8(14 + i, v ? 1 : 0));
  (c?.ints ?? []).forEach((v, i) => dv.setInt32(36 + i * 4, v, true));
  (c?.floats ?? []).forEach((v, i) => dv.setFloat32(76 + i * 4, v, true));
  dv.setUint8(116, 128);
  dv.setUint8(117, 127);
  return new Uint8Array(buf);
}


export function sendVisionRequest(frame: Uint8Array, label = 'PTZ·CCTV'): boolean {
  if (simEngine.active) {
    simEngine.hwNote(label);
    return false;
  }
  if (isDemo()) return true;
  return visionRequestViaDc(frame);
}

let reqSeq = 0;
export const visionRequest = {
  calcDoorHandlePose: (x: number, y: number, r: number, z = 0.05) =>
    sendVisionRequest(buildRequest(VISION_REQ.DOOR_HANDLE_POSE, ++reqSeq, [x, y, r, z]), '문 좌표'),
  calcDoorPose: (x: number, y: number, r: number, z = 0.05) =>
    sendVisionRequest(buildRequest(VISION_REQ.DOOR_POSE, ++reqSeq, [x, y, r, z]), '문 좌표'),
  startOakCalib: (mode: number, cams = 3) =>
    sendVisionRequest(buildVisionRequest(VISION_REQ.HAL_START_OAK_CALIB, { ints: [mode, cams] }), '카메라 캘리브'),
  startJigCalib: () => sendVisionRequest(buildRequest(VISION_REQ.HAL_START_JIG_CALIB, ++reqSeq), '카메라 캘리브'),
  stopCameraCalib: () => sendVisionRequest(buildRequest(VISION_REQ.HAL_STOP_CAMERA_CALIB, ++reqSeq), '카메라 캘리브'),
};

export const ptz = {
  velocity: (pan: number, tilt: number, zoom: number) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_PAN_TILT_ZOOM_VELOCITY_DEG, { floats: [pan, tilt, zoom] })),
  zoomX: (zoom: 1 | 3 | 8 | 16 | 32) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_ZOOM_X, { floats: [zoom] })),
  aimAt: (nx: number, ny: number) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_AIM_NORMALIZED, { floats: [nx, ny] })),
  goTo: (pan: number, tilt: number, zoom: number) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_PAN_TILT_RAD_ZOOM_X, { floats: [pan, tilt, zoom] })),
  focus: (mode: 0 | 1 | 2 | 3) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_FOCUS, { ints: [mode] })),
  digitalZoom: (on: boolean) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_DIGITAL_ZOOM, { bools: [on] })),
  osd: (on: boolean, title: string) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_OSD, { bools: [on], ints: osdTitleInts(title) })),
  lensReset: () =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_LENS_RESET)),
  snapshot: () =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_SNAPSHOT)),
  image: (change: { backlight?: boolean; defog?: boolean; wb?: number; autoFocus?: boolean; detect?: Partial<Record<DetectKey, boolean>> }) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_IMAGE, { ints: imageInts(change) })),
  mask: (op: Parameters<typeof maskReq>[0]) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_IMAGE, maskReq(op))),
  track: (box: [number, number, number, number] | null, color = false) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_TRACK, box ? { ints: [color ? 2 : 1], floats: box } : { ints: [0] })),
  eventActions: (bits: number) =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_EVENT_ACTION, { ints: [bits & 7] })),
  returnCenter: () =>
    sendVisionRequest(buildGeneralRequest(REQ_ID.PTZ_PAN_TILT_ZOOM_PERCENTAGE, { ints: [50, 50, 0] })),
  faceTemp: (on: boolean) =>
    sendVisionRequest(buildVisionRequest(REQ_ID.STREAMER_PTZ_FACE_TEMP, { bools: [on] })),
};

export const cctv = {
  zoom: (level: 1 | 2 | 4 | 6, x = 0, y = 0) =>
    sendVisionRequest(buildVisionRequest(REQ_ID.STREAMER_ZOOM_CCTV, { ints: [level], floats: [x, y], bools: [true] })),
  dayNight: (_ip: string, day: boolean, both = false) => {
    const mode = both ? 'both' : day ? 'day' : 'night';
    if (cctvDayNightHandlers.some((h) => h(mode))) return Promise.resolve();
    return Promise.resolve(sendUserCommand(PROGRAM.Motion, DAEMON_SERIAL_MSG, [], [0x21, both ? 0 : day ? 1 : 2]));
  },
};

export async function setNightMode(ip: string, night: boolean) {
  await actions.visionDayNight(ip, !night);
  const refused = (nm: string, has: boolean) => (e: Error) => { if (has) notify(`${t('야간 모드')} · ${nm} — ${restErrorText(e)}`, 'warn'); };
  cctv.dayNight(ip, !night).catch(refused('CCTV', hasCctvNow()));
  if (!night) actions.pduPower(ip, PDU_PORT.IRLED, false).catch(refused('IR LED', !!useTelemetry.getState().pdu?.irled));
}

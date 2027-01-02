import { FD_PORT, type FdPortState, type PduFdState } from '@/lib/pduFd';

export type FdDeviceRow = {
  nm: string; amps: number | null; status: string; state: FdPortState | 'part';
  on: boolean;
  ports: { index: number; state: FdPortState }[];
};

const DEVICES: { nm: string; ports: number[]; measured?: boolean }[] = [
  { nm: '12V LAN 0', ports: [FD_PORT.LAN_12V_1], measured: true },
  { nm: '12V LAN 1', ports: [FD_PORT.LAN_12V_2], measured: true },
  { nm: '12V LAN 2', ports: [FD_PORT.LAN_12V_3], measured: true },
  { nm: '12V WAN', ports: [FD_PORT.WAN_12V], measured: true },
  { nm: '12V 전방', ports: [FD_PORT.FRONT_12V] },
  { nm: '12V 후방', ports: [FD_PORT.HIND_12V] },
  { nm: '12V AMP', ports: [FD_PORT.AMP] },
  { nm: '5V 카메라', ports: [FD_PORT.CAMERA_0, FD_PORT.CAMERA_1, FD_PORT.CAMERA_2, FD_PORT.CAMERA_3, FD_PORT.CAMERA_4, FD_PORT.CAMERA_5] },
  { nm: '5V 오디오', ports: [FD_PORT.SIDE_CAM_LEFT, FD_PORT.SIDE_CAM_RIGHT] },
];

export function fdDeviceRows(fd: PduFdState): FdDeviceRow[] {
  return DEVICES.map((d) => {
    const ps = d.ports.map((i) => fd.portOut.find((p) => p.index === i));
    const on = ps.filter((p) => p?.state === 1).length;
    const state = ps.some((p) => p?.state === -1) ? -1 : on === ps.length ? 1 : on === 0 ? 0 : 'part';
    return {
      on: on > 0 && on === ps.filter((p) => p?.state !== -1).length,
      ports: d.ports.map((index, i) => ({ index, state: ps[i]?.state ?? 0 })),
      nm: d.nm, amps: d.measured ? ps[0]?.current ?? 0 : null, state,
      status: state === -1 ? 'ERROR' : state === 1 ? 'ON' : state === 0 ? 'OFF' : `${on}/${ps.length}`,
    };
  });
}

const PORT_GAP_MS = 150;

export async function setFdPorts(ports: FdDeviceRow['ports'], on: boolean, send: (index: number, on: boolean) => Promise<unknown>, gapMs = PORT_GAP_MS) {
  const todo = ports.filter((p) => p.state !== (on ? 1 : 0));
  for (let i = 0; i < todo.length; i++) {
    if (i > 0) await new Promise((r) => setTimeout(r, gapMs));
    await send(todo[i].index, on);
  }
}

import { describe, expect, it } from 'vitest';
import { fdDeviceRows, setFdPorts } from '@/lib/fdDevicePower';
import { FD_PORT, normalizePduFd } from '@/lib/pduFd';

const make = (over: Record<number, { state: number; voltage?: number; current?: number }>) => normalizePduFd({
  pdu_fd: { port_out: Array.from({ length: 19 }, (_, index) => ({ index, name: '', voltage: 5, current: 0, ...(over[index] ?? { state: 1 }) })) },
});
const row = (fd: ReturnType<typeof make>, nm: string) => fdDeviceRows(fd).find((r) => r.nm === nm)!;

describe('fdDeviceRows', () => {
  it('상단 포트는 실측 전류, 나머지는 재지 않음', () => {
    const fd = make({ [FD_PORT.LAN_12V_1]: { state: 1, voltage: 12, current: 0.82 } });
    expect(row(fd, '12V LAN 0')).toMatchObject({ amps: 0.82, status: 'ON' });
    expect(row(fd, '12V 전방').amps).toBeNull();
  });
  it('꺼진 포트', () => {
    expect(row(make({ [FD_PORT.WAN_12V]: { state: 0 } }), '12V WAN')).toMatchObject({ amps: 0, status: 'OFF' });
  });
  it('카메라 묶음 — 일부만 켜짐·오류', () => {
    expect(row(make({ [FD_PORT.CAMERA_1]: { state: 0 } }), '5V 카메라')).toMatchObject({ status: '5/6', state: 'part' });
    expect(row(make({ [FD_PORT.CAMERA_1]: { state: -1 } }), '5V 카메라').status).toBe('ERROR');
  });
  it('스위치 위치 — 고장 포트는 빼고 보고, 일부만 켜졌으면 꺼짐', () => {
    expect(row(make({}), '5V 카메라').on).toBe(true);
    expect(row(make({ [FD_PORT.CAMERA_1]: { state: -1 } }), '5V 카메라').on).toBe(true);
    expect(row(make({ [FD_PORT.CAMERA_1]: { state: 0 } }), '5V 카메라').on).toBe(false);
    expect(row(make({ [FD_PORT.AMP]: { state: -1 } }), '12V AMP').on).toBe(false);
  });
});

describe('setFdPorts', () => {
  it('바꿀 포트만 하나씩 차례로 보낸다', async () => {
    const { ports } = row(make({ [FD_PORT.CAMERA_1]: { state: 0 }, [FD_PORT.CAMERA_3]: { state: -1 } }), '5V 카메라');
    const sent: [number, boolean][] = [];
    let busy = 0;
    const send = async (i: number, on: boolean) => { expect(busy++).toBe(0); await Promise.resolve(); busy--; sent.push([i, on]); };
    await setFdPorts(ports, true, send, 0);
    expect(sent).toEqual([[FD_PORT.CAMERA_1, true], [FD_PORT.CAMERA_3, true]]);
    sent.length = 0;
    await setFdPorts(ports, false, send, 0);
    expect(sent.map(([i]) => i)).toEqual([FD_PORT.CAMERA_0, FD_PORT.CAMERA_2, FD_PORT.CAMERA_3, FD_PORT.CAMERA_4, FD_PORT.CAMERA_5]);
  });
  it('실패하면 거기서 멈춘다', async () => {
    const { ports } = row(make({}), '5V 카메라');
    let n = 0;
    await expect(setFdPorts(ports, false, async () => { n++; throw new Error('x'); }, 0)).rejects.toThrow('x');
    expect(n).toBe(1);
  });
});

import { useTheme } from '@/theme';
import { PortPanelArt, type PanelConn } from '@/components/panels/PortPanelArt';
import { t } from '@/lib/i18n';
import { FD_PORT, FD_PORTS, type PduFdState, type FdPortDef } from '@/lib/pduFd';

type Conn = PanelConn & { emo?: boolean };
const CONNS: Conn[] = [
  { key: 'addon', x: 320, y: 160, r: 52, pins: 4, label: 'PWR-CAN', port: FD_PORT.ARM_48V, screws: true },
  { key: 'lan2', x: 590, y: 150, r: 72, pins: 12, label: 'LAN 2', port: FD_PORT.LAN_12V_3, screws: true },
  { key: 'lan1', x: 862, y: 150, r: 72, pins: 12, label: 'LAN 1', port: FD_PORT.LAN_12V_2, screws: true },
  { key: 'aux', x: 115, y: 375, r: 52, pins: 6 },
  { key: 'emo', x: 318, y: 375, r: 52, pins: 6, label: 'EMO', emo: true, screws: true },
  { key: 'wan', x: 590, y: 375, r: 72, pins: 12, label: 'WAN', port: FD_PORT.WAN_12V, screws: true },
  { key: 'lan0', x: 862, y: 375, r: 72, pins: 12, label: 'LAN 0', port: FD_PORT.LAN_12V_1, screws: true },
];

const LEDS = [85, 145].flatMap((x) => [120, 165, 210, 255].map((y) => ({ x, y, r: 17 })));

export function FdPortPanelArt({ fd, onPress, compact, disabled }: {
  fd: PduFdState | null; onPress: (p: FdPortDef) => void; compact?: boolean; disabled?: boolean;
}) {
  const { c } = useTheme();

  const look = (k: Conn) => {
    const s = k.emo ? fd?.portIn[0] : k.port != null ? fd?.portOut[k.port] : undefined;
    if (!k.label) return { color: c.line2, sub: '' };
    if (!s) return { color: c.dim, sub: fd ? '' : t('수신 전') };
    if (k.emo && s.state !== -1) return s.state === 1 ? { color: c.redbright, sub: t('눌림'), alert: true } : { color: c.muted, sub: t('안 눌림') };
    const color = s.state === 1 ? c.green : s.state === -1 ? c.redbright : c.muted;
    const st = s.state === 1 ? 'ON' : s.state === -1 ? 'ERROR' : 'OFF';
    return { color, sub: k.emo ? st : `${st} ${s.voltage.toFixed(1)}V` };
  };
  const hit = (k: Conn) => {
    const def = k.port != null ? FD_PORTS.find((p) => p.index === k.port) : undefined;
    return def ? { name: t(def.nm), onPress: () => onPress(def) } : null;
  };

  return <PortPanelArt vh={520} conns={CONNS} leds={LEDS} look={look} hit={hit} compact={compact} disabled={!fd || disabled} />;
}

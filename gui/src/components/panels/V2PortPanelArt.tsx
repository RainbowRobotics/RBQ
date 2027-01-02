import { Circle, G, Rect } from 'react-native-svg';
import { useTheme } from '@/theme';
import { PortPanelArt, type PanelConn } from '@/components/panels/PortPanelArt';
import { DRIVE_RAILS, PDU_RAILS } from '@/components/panels/PowerPanel';
import { t } from '@/lib/i18n';
import { PDU_PORT, type PduState } from '@/lib/robotState';

const CONNS: PanelConn[] = [
  { key: 'lanL1', x: 441, y: 110, r: 69, pins: 12, label: '12V/LAN', port: PDU_PORT.CCTV },
  { key: 'lanL2', x: 441, y: 340, r: 69, pins: 12, label: '12V/LAN', port: PDU_PORT.LIDAR },
  { key: 'lanR', x: 680, y: 110, r: 69, pins: 12, label: '12V/LAN', port: PDU_PORT.COMM },
  { key: 'pwrCan', x: 680, y: 340, r: 58, pins: 4, label: 'PWR/CAN', port: PDU_PORT.ADD_48V },
  { key: 'emo', x: 441, y: 570, r: 55, pins: 6, label: 'EMO' },
  { key: 'power', x: 680, y: 570, r: 55, pins: 2, label: 'POWER', port: PDU_PORT.EXT_48V },
];
const LEDS = [450, 490, 530, 570].map((y) => ({ x: 311, y, r: 13 }));

export function V2PortPanelArt({ pdu, onPress, compact, disabled }: {
  pdu: PduState | null | undefined;
  onPress: (port: number) => void; compact?: boolean; disabled?: boolean;
}) {
  const { c } = useTheme();
  const drive = (k: PanelConn) => DRIVE_RAILS.find((r) => r.port === k.port);
  const rail = (k: PanelConn) => drive(k) ?? PDU_RAILS.find((r) => r.port === k.port);

  const look = (k: PanelConn) => {
    if (k.key === 'emo') return { color: c.muted, sub: '' };
    const r = rail(k);
    if (!r) return { color: c.line2, sub: '' };
    if (!pdu) return { color: c.dim, sub: t('수신 전') };
    const on = pdu[r.bit];
    const d = drive(k);
    const st = on ? 'ON' : 'OFF';
    return { color: on ? c.green : c.muted, sub: d ? `${st} ${pdu.rails[d.railKey].v.toFixed(1)}V` : `${t(r.nm)} · ${st}` };
  };
  const hit = (k: PanelConn) => {
    const r = rail(k);
    return r ? { name: t(r.nm), onPress: () => onPress(r.port) } : null;
  };

  return (
    <PortPanelArt vh={700} conns={CONNS} leds={LEDS} look={look} hit={hit} compact={compact} disabled={!pdu || disabled}>
      <Circle cx={150} cy={160} r={104} fill="none" stroke={c.line2} strokeWidth={3} />
      <Circle cx={150} cy={160} r={80} fill="none" stroke={c.line2} strokeWidth={2} />
      <Circle cx={150} cy={510} r={82} fill="none" stroke={c.line2} strokeWidth={3} />
      <Circle cx={150} cy={510} r={54} fill="none" stroke={c.line2} strokeWidth={2} />
      {[110, 340].map((y) => (
        <G key={y}>
          <Circle cx={880} cy={y} r={62} fill="none" stroke={c.line2} strokeWidth={3} />
          <Rect x={846} y={y - 13} width={68} height={26} rx={13} fill="none" stroke={c.line2} strokeWidth={3} />
        </G>
      ))}
    </PortPanelArt>
  );
}

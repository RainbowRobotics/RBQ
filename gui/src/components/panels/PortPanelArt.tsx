import { View } from 'react-native';
import Svg, { G, Rect, Circle, Text as SvgText } from 'react-native-svg';
import { useTheme } from '@/theme';
import { Tappable } from '@/components/anim';

const VW = 1000;

type Pins = 2 | 4 | 6 | 12;
export type PanelConn = { key: string; x: number; y: number; r: number; pins: Pins; label?: string; port?: number; screws?: boolean };

function pinXY(pins: Pins): [number, number][] {
  const ring = (n: number, rr: number, a0: number) =>
    Array.from({ length: n }, (_, i) => {
      const a = a0 + (i * 2 * Math.PI) / n;
      return [rr * Math.cos(a), rr * Math.sin(a)] as [number, number];
    });
  if (pins === 12) return [...ring(3, 0.22, -Math.PI / 2), ...ring(9, 0.5, -Math.PI / 2)];
  if (pins === 6) return [[0, 0], ...ring(5, 0.36, -Math.PI / 2)];
  if (pins === 2) return [[0, -0.22], [0, 0.22]];
  return [[-0.2, -0.2], [0.2, -0.2], [-0.2, 0.2], [0.2, 0.2]];
}

export function PortPanelArt({ vh, conns, leds, look, hit, compact, disabled, children }: {
  vh: number; conns: PanelConn[]; leds: { x: number; y: number; r: number }[];
  look: (k: PanelConn) => { color: string; sub: string; alert?: boolean };
  hit: (k: PanelConn) => { name: string; onPress: () => void } | null;
  compact?: boolean; disabled?: boolean;
  children?: React.ReactNode;
}) {
  const { c, fonts } = useTheme();
  return (
    <View style={{ width: '100%', maxWidth: 560, aspectRatio: VW / vh, alignSelf: 'center', marginVertical: 12 }}>
      <Svg width="100%" height="100%" viewBox={`0 0 ${VW} ${vh}`}>
        <Rect x={8} y={8} width={VW - 16} height={vh - 16} rx={24} fill="none" stroke={c.line2} strokeWidth={3} />
        {leds.map((l) => (
          <Circle key={`led-${l.x}-${l.y}`} cx={l.x} cy={l.y} r={l.r} fill="none" stroke={c.line2} strokeWidth={2} />
        ))}
        {children}
        {conns.map((k) => {
          const { color, sub, alert } = look(k);
          const on = color === c.green || !!alert;
          return (
            <G key={k.key}>
              {k.screws && [-18, 18].map((dy) => (
                <Circle key={dy} cx={k.x - k.r - 34} cy={k.y + dy} r={6} fill="none" stroke={c.line2} strokeWidth={2} />
              ))}
              <Circle cx={k.x} cy={k.y} r={k.r} fill={color} fillOpacity={on ? 0.14 : 0} stroke={color} strokeWidth={on ? 5 : 3} />
              <Circle cx={k.x} cy={k.y} r={k.r * 0.72} fill="none" stroke={color} strokeWidth={2} />
              {pinXY(k.pins).map(([px, py], i) => (
                <Circle key={i} cx={k.x + px * k.r} cy={k.y + py * k.r} r={k.r * 0.075} fill={color} />
              ))}
              {k.label && (
                <SvgText fontFamily={fonts.ui} x={k.x} y={k.y + k.r + (compact ? 38 : 28)} fontSize={compact ? 36 : 24} fontWeight="700" fill={alert ? color : c.text} textAnchor="middle">{alert && compact ? `${k.label} ${sub}` : k.label}</SvgText>
              )}
              {!!sub && !compact && (
                <SvgText fontFamily={fonts.ui} x={k.x} y={k.y + k.r + 54} fontSize={18} fill={color === c.line2 ? c.dim : color} textAnchor="middle">{sub}</SvgText>
              )}
            </G>
          );
        })}
      </Svg>
      {conns.map((k) => {
        const h = hit(k);
        if (!h) return null;
        return (
          <Tappable key={k.key} disabled={disabled} onPress={h.onPress} accessibilityLabel={`${k.label} — ${h.name}`}
            style={{
              position: 'absolute', borderRadius: 999,
              left: `${((k.x - k.r) / VW) * 100}%`, top: `${((k.y - k.r) / vh) * 100}%`,
              width: `${((2 * k.r) / VW) * 100}%`, height: `${((2 * k.r) / vh) * 100}%`,
            }}>
            <View style={{ flex: 1 }} />
          </Tappable>
        );
      })}
    </View>
  );
}

import { useEffect } from 'react';
import { StyleSheet } from 'react-native';
import Animated, { Easing, useAnimatedStyle, useSharedValue, withTiming } from 'react-native-reanimated';
import Svg, { Circle, Path } from 'react-native-svg';

export const INK = '#ffffff';
export const HALO = 'rgba(0,0,0,0.5)';

export function Haloed({ d, color, w = 1.6, opacity = 1 }: { d: string; color: string; w?: number; opacity?: number }) {
  return (
    <>
      <Path d={d} stroke={HALO} strokeWidth={w + 2} strokeLinecap="round" strokeLinejoin="round" fill="none" opacity={opacity} />
      <Path d={d} stroke={color} strokeWidth={w} strokeLinecap="round" strokeLinejoin="round" fill="none" opacity={opacity} />
    </>
  );
}

const RET = 76;
export const RC = RET / 2;
export function Reticle({ accent }: { accent: string }) {
  const g = 7, l = 11;
  const ticks = `M${RC} ${RC - g - l}V${RC - g} M${RC} ${RC + g}V${RC + g + l} M${RC - g - l} ${RC}H${RC - g} M${RC + g} ${RC}H${RC + g + l}`;
  return (
    <Svg width={RET} height={RET}>
      <Circle cx={RC} cy={RC} r={27} stroke={HALO} strokeWidth={3} fill="none" />
      <Circle cx={RC} cy={RC} r={27} stroke={accent} strokeWidth={1.2} fill="none" opacity={0.9} />
      <Haloed d={ticks} color={INK} w={1.8} />
      <Circle cx={RC} cy={RC} r={2.6} fill={HALO} />
      <Circle cx={RC} cy={RC} r={1.5} fill={INK} />
    </Svg>
  );
}

const TGT = 48;
export const TC = TGT / 2;
export function Target({ color, filled }: { color: string; filled?: boolean }) {
  const r = 13, o = 20;
  const ticks = `M${TC} ${TC - o}V${TC - r - 2} M${TC} ${TC + r + 2}V${TC + o} M${TC - o} ${TC}H${TC - r - 2} M${TC + r + 2} ${TC}H${TC + o}`;
  return (
    <Svg width={TGT} height={TGT}>
      <Circle cx={TC} cy={TC} r={r} stroke={HALO} strokeWidth={4} fill="none" />
      <Circle cx={TC} cy={TC} r={r} stroke={color} strokeWidth={2} fill={filled ? color : 'none'} fillOpacity={0.18} />
      <Haloed d={ticks} color={color} w={2} />
      <Circle cx={TC} cy={TC} r={2.2} fill={color} />
    </Svg>
  );
}

export function SentMarker({ x, y, color, onDone }: { x: number; y: number; color: string; onDone: () => void }) {
  const p = useSharedValue(0);
  useEffect(() => {
    p.value = withTiming(1, { duration: 480, easing: Easing.out(Easing.cubic) });
    const t = setTimeout(onDone, 520);
    return () => clearTimeout(t);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  const st = useAnimatedStyle(() => ({ opacity: 1 - p.value, transform: [{ scale: 1 - p.value * 0.55 }] }));
  return (
    <Animated.View pointerEvents="none" style={[styles.abs, st, { left: x - TC, top: y - TC }]}>
      <Target color={color} filled />
    </Animated.View>
  );
}

const styles = StyleSheet.create({
  abs: { position: 'absolute', left: 0, top: 0 },
});

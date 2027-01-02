import { useEffect, useRef, useState, type ComponentProps, type ReactNode } from 'react';
import { Animated, Pressable, type StyleProp, type View, type ViewStyle } from 'react-native';

type Props = ComponentProps<typeof Pressable>;

const webHoldStyle = {
  touchAction: 'none',
  userSelect: 'none',
  WebkitTouchCallout: 'none',
} as unknown as ViewStyle;

export function HoldPressable({ style, ...props }: Props) {
  const ref = useRef<View>(null);

  useEffect(() => {
    const el = ref.current as unknown as HTMLElement | null;
    if (!el?.addEventListener) return;
    const stopTouchGesture = (event: TouchEvent) => event.preventDefault();
    const stopContextMenu = (event: Event) => event.preventDefault();
    el.addEventListener('touchstart', stopTouchGesture, { passive: false });
    el.addEventListener('contextmenu', stopContextMenu);
    return () => {
      el.removeEventListener('touchstart', stopTouchGesture);
      el.removeEventListener('contextmenu', stopContextMenu);
    };
  }, []);

  return (
    <Pressable
      ref={ref}
      {...props}
      style={typeof style === 'function'
        ? (state) => [style(state), webHoldStyle]
        : [style, webHoldStyle]}
    />
  );
}

const HOLD_MS = 800;

export function HoldToFire({ onFire, style, fill = 'rgba(255,255,255,0.24)', children }: {
  onFire: () => void; style: StyleProp<ViewStyle>; fill?: string; children?: (holding: boolean) => ReactNode;
}) {
  const [holding, setHolding] = useState(false);
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const progress = useRef(new Animated.Value(0)).current;
  useEffect(() => () => { if (timer.current) clearTimeout(timer.current); }, []);
  const start = () => {
    setHolding(true);
    Animated.timing(progress, { toValue: 1, duration: HOLD_MS, useNativeDriver: false }).start();
    timer.current = setTimeout(() => {
      setHolding(false);
      timer.current = null;
      onFire();
    }, HOLD_MS);
  };
  const cancel = () => {
    if (timer.current) { clearTimeout(timer.current); timer.current = null; }
    progress.stopAnimation(() => progress.setValue(0));
    setHolding(false);
  };
  return (
    <HoldPressable onPressIn={start} onPressOut={cancel} style={[{ overflow: 'hidden' }, style]}>
      <Animated.View pointerEvents="none" style={{
        position: 'absolute', left: 0, top: 0, bottom: 0, backgroundColor: fill,
        width: progress.interpolate({ inputRange: [0, 1], outputRange: ['0%', '100%'] }),
      }} />
      {children?.(holding)}
    </HoldPressable>
  );
}

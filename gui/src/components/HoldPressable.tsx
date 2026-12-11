import { useEffect, useRef, type ComponentProps } from 'react';
import { Pressable, type View, type ViewStyle } from 'react-native';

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

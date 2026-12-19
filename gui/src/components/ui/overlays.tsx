import { useState } from 'react';
import { Platform, Pressable, StyleSheet, View, Modal as RNModal, type ModalProps, type StyleProp, type ViewStyle , ScrollView , Text, KeyboardAvoidingView } from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import Animated, { FadeIn, FadeInUp, FadeOut, type AnimatedStyle } from 'react-native-reanimated';
import { GestureHandlerRootView } from 'react-native-gesture-handler';
import { LinearGradient } from 'expo-linear-gradient';
import { useTheme } from '@/theme';
import { unfoldDown, foldUp, unfoldUp, foldDown, popIn, popOut } from '@/components/anim';

export const MODAL_ORIENTATIONS: ModalProps['supportedOrientations'] = ['landscape'];
export const KEYBOARD_AVOID = Platform.OS === 'web' ? undefined : 'padding' as const;

const popoverInFromBottom = Platform.OS === 'web' ? FadeInUp.duration(180) : unfoldUp;

export function Popover({
  onClose, style, animatedStyle, children, dim = false, backdropZ, scroll = true, portal = true,
}: {
  onClose: () => void;
  style?: StyleProp<ViewStyle>;
  animatedStyle?: AnimatedStyle<ViewStyle>;
  children: React.ReactNode;
  dim?: boolean;
  portal?: boolean | 'all';
  backdropZ?: number;
  scroll?: boolean;
}) {
  const { c } = useTheme();
  const flat = StyleSheet.flatten(style) ?? {};
  const fromBottom = flat.bottom != null && flat.top == null;
  const origin = `${fromBottom ? 'bottom' : 'top'} ${flat.right != null && flat.left == null ? 'right' : 'left'}`;
  const [contentH, setContentH] = useState(0);
  const [viewH, setViewH] = useState(0);
  const [atEnd, setAtEnd] = useState(false);
  const body = (
    <>
      <Animated.View
        entering={dim ? FadeIn.duration(120) : undefined}
        exiting={dim ? FadeOut.duration(90) : undefined}
        style={[StyleSheet.absoluteFill, dim && { backgroundColor: c.scrim }, { zIndex: backdropZ ?? 30 }]}
      >
        <Pressable style={StyleSheet.absoluteFill} onPress={onClose} />
      </Animated.View>
      <Animated.View
        entering={fromBottom ? popoverInFromBottom : unfoldDown}
        exiting={fromBottom ? foldDown : foldUp}
        style={[styles.pop, { transformOrigin: origin } as ViewStyle, style, animatedStyle]}
      >
        <LinearGradient colors={[c.sheetA, c.sheetB]} style={[styles.popInner, typeof flat.maxHeight === 'number' ? { maxHeight: flat.maxHeight } : null, { borderColor: c.line }]}>
          {scroll ? (
            <ScrollView showsVerticalScrollIndicator={false} style={{ flexShrink: 1 }} contentContainerStyle={{ flexGrow: 1 }}
              keyboardShouldPersistTaps="handled"
              onContentSizeChange={(_w, h) => setContentH(h)}
              onLayout={(e) => setViewH(e.nativeEvent.layout.height)}
              onScroll={(e) => setAtEnd(e.nativeEvent.contentOffset.y + e.nativeEvent.layoutMeasurement.height >= e.nativeEvent.contentSize.height - 4)}
              scrollEventThrottle={16}>
              {children}
            </ScrollView>
          ) : children}
          {scroll && contentH > viewH + 4 && !atEnd && (
            <View pointerEvents="none" style={[styles.moreHint, { backgroundColor: c.sheetB }]}>
              <Text style={{ color: c.dim, fontSize: 11, fontWeight: '700' }}>▾</Text>
            </View>
          )}
        </LinearGradient>
      </Animated.View>
    </>
  );
  if (portal === 'all' || (portal && Platform.OS !== 'web')) {
    return (
      <RNModal transparent visible animationType="none" onRequestClose={onClose} supportedOrientations={MODAL_ORIENTATIONS}>
        <GestureHandlerRootView style={StyleSheet.absoluteFill} pointerEvents="box-none">{body}</GestureHandlerRootView>
      </RNModal>
    );
  }
  return body;
}

const cardIn = Platform.OS === 'web' ? FadeIn.duration(130) : popIn;

export function Modal({
  onClose, children, dismissable = true, fit = false,
}: {
  onClose: () => void;
  children: React.ReactNode;
  dismissable?: boolean;
  fit?: boolean;
}) {
  const insets = useSafeAreaInsets();
  return (
    <RNModal transparent visible animationType="none" onRequestClose={onClose} supportedOrientations={MODAL_ORIENTATIONS}>
    <View style={[styles.scrimWrap, { paddingLeft: insets.left, paddingRight: insets.right, paddingTop: insets.top, paddingBottom: insets.bottom }]} pointerEvents="box-none">
      <Animated.View entering={FadeIn.duration(130)} exiting={FadeOut.duration(110)} style={styles.scrim}>
        <Pressable style={StyleSheet.absoluteFill} onPress={dismissable ? onClose : undefined} />
      </Animated.View>
      <KeyboardAvoidingView behavior={KEYBOARD_AVOID} style={StyleSheet.absoluteFill} pointerEvents="box-none">
      {fit ? (
        <View style={[styles.fill, styles.modalFit]} pointerEvents="box-none">
          <Pressable style={StyleSheet.absoluteFill} onPress={dismissable ? onClose : undefined} />
          <Animated.View entering={cardIn} exiting={popOut} style={styles.fitCard}>
            {children}
          </Animated.View>
        </View>
      ) : (
      <ScrollView style={styles.fill} contentContainerStyle={styles.modalScroll}
                  showsVerticalScrollIndicator={false} keyboardShouldPersistTaps="handled">
        <Pressable style={StyleSheet.absoluteFill} onPress={dismissable ? onClose : undefined} />
        <Animated.View entering={cardIn} exiting={popOut}>
          {children}
        </Animated.View>
      </ScrollView>
      )}
      </KeyboardAvoidingView>
    </View>
    </RNModal>
  );
}

const styles = StyleSheet.create({
  moreHint: { position: 'absolute', left: 0, right: 0, bottom: 0, height: 16, alignItems: 'center', justifyContent: 'center', opacity: 0.92 },
  pop: { position: 'absolute', zIndex: 40, overflow: 'hidden' },
  popInner: { borderWidth: 1, borderRadius: 14, padding: 14, maxHeight: '100%', flexShrink: 1 },
  scrimWrap: { position: 'absolute', top: 0, left: 0, right: 0, bottom: 0, alignItems: 'center', justifyContent: 'center', zIndex: 50 },
  modalScroll: { flexGrow: 1, alignItems: 'center', justifyContent: 'center', padding: 12 },
  modalFit: { alignItems: 'center', justifyContent: 'center', padding: 12 },
  fitCard: { flex: 1, minHeight: 0, maxHeight: 760 },
  fill: { flex: 1 },
  scrim: { position: 'absolute', top: 0, left: 0, right: 0, bottom: 0, backgroundColor: 'rgba(4,5,9,0.66)' },
});

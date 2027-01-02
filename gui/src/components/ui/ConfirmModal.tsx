import { useState } from 'react';
import { ScrollView, Text, View, useWindowDimensions } from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { create } from 'zustand';
import { persist, createJSONStorage } from 'zustand/middleware';
import AsyncStorage from '@react-native-async-storage/async-storage';
import { RBConfirm, RBDialog } from '@/rb/components/RBDialog';
import { RBLabelButton } from '@/rb/components/RBLabelButton';
import { Icon, type IconName } from '@/components/Icon';
import { useTheme } from '@/theme';
import { RbModal } from '@/rb/components/RBOverlayModal';
import { RBCheckBox } from '@/rb/components/RBCheckBox';
import { t } from '@/lib/i18n';

const SKIP_MS = 24 * 60 * 60 * 1000;

type SkipState = { until: Record<string, number>; setSkip: (key: string) => void };
const useConfirmSkip = create<SkipState>()(
  persist(
    (set, get) => ({
      until: {},
      setSkip: (key) => set({ until: { ...get().until, [key]: Date.now() + SKIP_MS } }),
    }),
    { name: 'rbq-confirm-skip', storage: createJSONStorage(() => AsyncStorage) },
  ),
);

export function confirmSkipped(key: string): boolean {
  const u = useConfirmSkip.getState().until[key];
  return !!u && Date.now() < u;
}

export function ConfirmModal({ title, message, confirmLabel, cancelLabel, danger = true, skipKey, onConfirm, onCancel, onClose, icon, children }: {
  title: string;
  message?: string;
  confirmLabel: string;
  cancelLabel?: string;
  danger?: boolean;
  skipKey?: string;
  onConfirm: () => void;
  onCancel?: () => void;
  onClose: () => void;
  icon?: IconName;
  children?: React.ReactNode;
}) {
  const [skip, setSkip] = useState(false);
  const extra = children || skipKey != null;
  const { c, fonts } = useTheme();
  const insets = useSafeAreaInsets();
  const { height } = useWindowDimensions();
  const bodyMax = Math.max(96, height - insets.top - insets.bottom - 200);
  return (
    <RbModal visible onRequestClose={onClose}>
    <View style={{ position: 'absolute', top: insets.top, bottom: insets.bottom, left: insets.left, right: insets.right }}>
    {icon ? (
      <RBDialog open minWidth={340} onEscape={onClose}>
        <View style={{ width: 340, maxWidth: '100%', alignSelf: 'center', alignItems: 'center', paddingHorizontal: 24, paddingTop: 28, paddingBottom: 20 }}>
          <View style={{ width: 56, height: 56, borderRadius: 28, alignItems: 'center', justifyContent: 'center' }}>
            <View style={{ position: 'absolute', top: 0, bottom: 0, left: 0, right: 0, borderRadius: 28, backgroundColor: danger ? c.redbright : c.green, opacity: 0.12 }} />
            <Icon name={icon} size={28} color={danger ? c.redbright : c.green} />
          </View>
          <Text style={{ color: c.text, fontFamily: fonts.ui, fontSize: 18, fontWeight: '700', textAlign: 'center', marginTop: 16 }}>{title}</Text>
          {!!message && <Text style={{ color: c.muted, fontFamily: fonts.ui, fontSize: 14, lineHeight: 21, textAlign: 'center', marginTop: 8 }}>{message}</Text>}
          <View style={{ flexDirection: 'row', gap: 10, alignSelf: 'stretch', marginTop: 24 }}>
            <RBLabelButton size="md" variant="outlined" onPress={onCancel ?? onClose} style={{ flex: 1, height: 44, justifyContent: 'center' }}>{cancelLabel ?? t('취소')}</RBLabelButton>
            <RBLabelButton size="md" variant={danger ? 'danger' : 'success'} onPress={onConfirm} style={{ flex: 1, height: 44, justifyContent: 'center' }}>{confirmLabel}</RBLabelButton>
          </View>
        </View>
      </RBDialog>
    ) : <RBConfirm open title={title} description={message} yesVariant={danger ? 'danger' : 'success'}
      buttonText={{ yes: confirmLabel, no: cancelLabel ?? t('취소') }}
      onCancel={onCancel ?? onClose} onOpenChange={(o) => { if (!o) onClose(); }}
      onConfirm={() => { if (skip && skipKey != null) useConfirmSkip.getState().setSkip(skipKey); onConfirm(); }}
      content={extra ? (
        <ScrollView style={{ maxHeight: bodyMax }} contentContainerStyle={{ gap: 12 }}>
          {children}
          {skipKey != null && <RBCheckBox checked={skip} onChange={setSkip}>{t('하루 동안 묻지 않음')}</RBCheckBox>}
        </ScrollView>
      ) : undefined} />}
    </View>
    </RbModal>
  );
}

import { View, useWindowDimensions } from 'react-native';
import { Popover } from '@/components/ui/overlays';
import { H2, SBtn } from '@/components/panels/settings/common';
import { HumanFollowingPanel } from '@/components/panels/HumanFollowingPanel';
import { dockAnchor } from './ToolRail';
import { t } from '@/lib/i18n';

export function HumanFollowingPopover({ onClose }: { onClose: () => void }) {
  const { width, height } = useWindowDimensions();
  const anchor = dockAnchor(height);
  const panelWidth = Math.min(1000, width - 24);
  return (
    <Popover onClose={onClose} scroll={false} style={{
      ...anchor, width: panelWidth, left: Math.min(anchor.left, width - panelWidth - 12),
    }}>
      <View style={{ flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between' }}>
        <H2>{t('사람 추종')}</H2>
        <SBtn kind="ghost" icon="x" label={t('닫기')} onPress={onClose} />
      </View>
      <View style={{ height: Math.min(640, anchor.maxHeight - 72) }}>
        <HumanFollowingPanel />
      </View>
    </Popover>
  );
}

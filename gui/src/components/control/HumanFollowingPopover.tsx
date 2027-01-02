import { View, useWindowDimensions } from 'react-native';
import { Popover } from '@/components/ui/overlays';
import { HumanFollowingPanel } from '@/components/panels/HumanFollowingPanel';
import { followingAppRunning } from '@/components/panels/HumanFollowingControls';
import { useTelemetry } from '@/store/telemetry';
import { dockAnchor } from './ToolRail';

export function HumanFollowingPopover({ onClose, onFront }: { onClose: () => void; onFront: () => void }) {
  const { width, height } = useWindowDimensions();
  const anchor = dockAnchor(height);
  const off = useTelemetry(followingAppRunning) !== true;
  const panelWidth = Math.min(off ? 328 : 400, width - 24);
  return (
    <Popover onClose={onClose} scroll={false} style={{
      ...anchor, width: panelWidth, left: Math.min(anchor.left, width - panelWidth - 12),
    }}>
      <View style={off ? undefined : { maxHeight: Math.min(490, anchor.maxHeight - 72) }}>
        <HumanFollowingPanel onFront={onFront} />
      </View>
    </Popover>
  );
}

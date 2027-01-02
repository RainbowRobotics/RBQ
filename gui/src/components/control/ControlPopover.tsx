import { useState } from 'react';
import { View, Text, StyleSheet, useWindowDimensions } from 'react-native';
import { useViewport } from '@/store/viewport';
import { useTheme } from '@/theme';
import { Popover } from '@/components/ui/overlays';
import { Toggle, Segmented } from '@/components/ui/controls';
import { dockAnchor } from '@/components/control/ToolRail';
import { useSettings, useDevMode } from '@/store/settings';
import { useTelemetry } from '@/store/telemetry';
import { useRobot } from '@/store/robot';
import { actions, rest } from '@/lib/rest';
import { MOTION_KEY_MAPPING_ONOFF, PROGRAM, type GaitKeymapMode } from '@/lib/robotState';
import { useNotMine } from '@/lib/spectating';
import { notify } from '@/components/DoneToast';
import { GamepadInputMap } from '@/components/GamepadInputMap';
import { useInputMode } from '@/store/inputMode';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

function Row({ nm, sub, children }: { nm: string; sub?: string; children: React.ReactNode }) {
  const { c } = useTheme();
  return (
    <View style={[styles.row, { borderBottomColor: c.line2 }]}>
      <View style={{ flex: 1 }}>
        <Text style={{ color: c.text, fontSize: 11.5, fontWeight: '600' }}>{nm}</Text>
        {!!sub && <Text style={{ color: c.dim, fontSize: 9.5, marginTop: 2 }}>{sub}</Text>}
      </View>
      {children}
    </View>
  );
}

export function ControlPopover({ onClose }: { onClose: () => void }) {
  const { c } = useTheme();
  const isSim = useViewport((v) => v.key) === 'sim';
  const { height: winH } = useWindowDimensions();
  const devMode = useDevMode();
  const uiMode = useSettings((s) => s.gpUiMode);
  const setUiMode = useSettings((s) => s.setGpUiMode);
  const extJoy = useTelemetry((s) => !!s.robot?.extJoy);
  const gaitKeymapMode = useTelemetry((s) => s.robot?.gaitKeymapMode);
  const allButtons = useSettings((s) => s.gpAllButtons);
  const notMine = useNotMine();
  const [keymapPending, setKeymapPending] = useState(false);
  const ip = useRobot((s) => s.ip);
  const connected = useRobot((s) => s.conn === 'connected');
  const keymapLocked = !connected || notMine || keymapPending;
  const inputMode = useInputMode();
  const pos = { ...dockAnchor(winH), width: 250 };
  async function changeKeymap(mode: GaitKeymapMode) {
    if (keymapLocked || mode === gaitKeymapMode) return;
    setKeymapPending(true);
    try {
      await rest.commandStruct(ip, PROGRAM.Motion, MOTION_KEY_MAPPING_ONOFF, {
        char: [mode === 'off' ? 0 : 1, mode === 'basic' ? 1 : 0],
      });
    } catch {
      notify(t('키매핑 설정을 변경하지 못했습니다.'), 'warn');
    } finally {
      setKeymapPending(false);
    }
  }
  return (
    <Popover onClose={onClose} style={pos}>
      <Text style={styles.head}>{t('조종')}</Text>
      <View style={{ paddingTop: 9, paddingBottom: 6 }}>
        <Text style={{ color: '#8b96a3', fontSize: 9.5, marginBottom: 5 }}>{t('입력 모드 — 자동 = 패드가 붙으면 패드')}</Text>
      </View>
      <Segmented value={uiMode} onChange={setUiMode}
        options={[{ key: 'auto' as const, label: t('자동') },
          { key: 'virtual' as const, label: t('가상') },
          { key: 'gamepad' as const, label: t('패드') }]} />
      {devMode && !isSim && (
        <Row nm={t('외부 조종 (SLAM·SDK)')} sub={t('외부에 조종권을 넘김')}>
          <Toggle accessibilityLabel={t('외부 조종 (SLAM·SDK)')} value={extJoy}
            onChange={(v) => actions.gamepadExternal(ip, v).catch((e) => notify(`${t('외부 조종 (SLAM·SDK)')} — ${restErrorText(e)}`, 'warn'))} />
        </Row>
      )}
      {devMode && gaitKeymapMode != null && (
        <>
          <Row nm={t('키매핑 사용')} sub={allButtons ? undefined : t('앱 게임패드는 전체 버튼 전송을 켜야 합니다.')}>
            <Toggle accessibilityLabel={t('키매핑 사용')} value={gaitKeymapMode !== 'off'}
              disabled={keymapLocked} onChange={(on) => { void changeKeymap(on ? 'all' : 'off'); }} />
          </Row>
          {gaitKeymapMode !== 'off' && (
            <View style={styles.keymapOptions}>
              <Segmented value={gaitKeymapMode} disabled={keymapLocked}
                options={[{ key: 'all', label: t('모든 키매핑') }, { key: 'basic', label: t('기본보행만') }]}
                onChange={(mode) => { void changeKeymap(mode); }} />
              {gaitKeymapMode === 'basic' && (
                <View style={styles.keymapHelp}>
                  {[
                    { gait: 'RL_WALK', keys: 'L1 + B' },
                    { gait: 'RL_WALK_VISION', keys: 'R1 + B' },
                  ].map(({ gait, keys }) => (
                    <View key={gait} style={styles.shortcutRow}>
                      <Text style={[styles.shortcutLabel, { color: c.muted }]}>{gait}</Text>
                      <Text style={[styles.shortcutKeys, { color: c.text, borderColor: c.line2 }]}>{keys}</Text>
                    </View>
                  ))}
                </View>
              )}
            </View>
          )}
        </>
      )}
      {uiMode !== 'virtual' && inputMode === 'gamepad' && <GamepadInputMap inline scale={0.58} />}
    </Popover>
  );
}

const styles = StyleSheet.create({
  head: { color: '#8b96a3', fontSize: 11, fontWeight: '700', marginBottom: 6 },
  row: { flexDirection: 'row', alignItems: 'center', gap: 10, paddingVertical: 9, borderBottomWidth: 1 },
  keymapOptions: { paddingVertical: 8, gap: 5 },
  keymapHelp: { gap: 4, paddingTop: 3 },
  shortcutRow: { flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between' },
  shortcutLabel: { fontSize: 10 },
  shortcutKeys: { fontSize: 10, fontWeight: '600', borderWidth: 1, borderRadius: 4, paddingHorizontal: 6, paddingVertical: 2 },
});

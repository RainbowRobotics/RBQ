import { View, Text, StyleSheet, Platform } from 'react-native';
import { LinearGradient } from 'expo-linear-gradient';
import { useTheme } from '@/theme';
import { Tappable } from '@/components/anim';
import { Modal } from '@/components/ui/overlays';
import { useRobot } from '@/store/robot';
import { suggestStaticIp, maskToPrefix } from '@/lib/staticIp';
import { installId } from '@/lib/installId';
import * as IntentLauncher from 'expo-intent-launcher';
import { t } from '@/lib/i18n';

const openWifiSettings = () => { IntentLauncher.startActivityAsync(IntentLauncher.ActivityAction.WIFI_SETTINGS).catch(() => {}); };

const STEPS: Record<'android' | 'ios' | 'other', string[]> = {
  android: [
    '[WiFi 설정 열기]를 누르고 그 와이파이를 누릅니다(이미 저장된 망이면 옆 ⚙ 또는 길게 누르기 › 네트워크 수정).',
    '고급(더보기) › IP 설정을 DHCP 에서 고정(정적)으로 바꿉니다.',
    "아래 값을 넣고 저장합니다 — 네트워크 접두사 길이(삼성은 '네트워크 식별자 길이')는 아래 숫자, DNS 를 물으면 게이트웨이와 같게.",
    "'인터넷 연결 확실치 않음'(인터넷 없음) 창이 뜨면 계속 연결을 고릅니다(삼성은 [항상 연결]) — 로봇 망은 인터넷이 없습니다.",
  ],
  ios: [
    '설정 › Wi-Fi 에서 그 와이파이 옆 ⓘ 를 누릅니다.',
    'IP 구성 › 수동을 고릅니다.',
    '아래 IP 주소·서브넷 마스크·라우터(게이트웨이)를 넣고 저장합니다.',
  ],
  other: [
    '이 기기의 와이파이(네트워크) 설정에서 그 와이파이의 IP 설정을 수동(고정)으로 바꿉니다.',
    '아래 값을 넣고 저장합니다.',
  ],
};

export function StaticIpGuide({ onClose }: { onClose: () => void }) {
  const { c, fonts, radius } = useTheme();
  const robotIp = useRobot((s) => s.ip);
  const v = suggestStaticIp(robotIp, installId());
  const os = Platform.OS === 'android' ? 'android' : Platform.OS === 'ios' ? 'ios' : 'other';
  const rows: [string, string][] = [
    [t('IP 주소'), v.address],
    [t('서브넷 마스크'), `${v.mask}  (${t('접두사 길이')} ${maskToPrefix(v.mask)})`],
    [t('게이트웨이(라우터)'), v.gateway],
  ];
  return (
    <Modal onClose={onClose}>
      <LinearGradient colors={[c.modalA, c.modalB]} style={[styles.box, { borderColor: c.line }]}>
        <Text style={{ color: c.text, fontSize: 14, fontWeight: '700' }}>{t('고정 IP 넣는 법')}</Text>
        <Text style={{ color: c.muted, fontSize: 11.5, lineHeight: 17 }}>
          {t('DHCP 가 꺼진 와이파이에서는 이 기기가 주소를 못 받아 로봇에 붙지 못합니다. 이 기기는 앱이 IP 를 바꿀 수 없어(OS 정책) 기기 설정에서 직접 넣어야 합니다.')}
        </Text>
        <View style={{ gap: 6 }}>
          {STEPS[os].map((s, i) => (
            <Text key={s} style={{ color: c.text, fontSize: 12, lineHeight: 17 }}>{i + 1}. {t(s)}</Text>
          ))}
        </View>
        <View style={[styles.vals, { backgroundColor: c.bg, borderColor: c.line, borderRadius: radius.md }]}>
          {rows.map(([k, val]) => (
            <View key={k} style={styles.valRow}>
              <Text style={{ color: c.dim, fontSize: 11, width: 120 }}>{k}</Text>
              <Text selectable style={{ color: c.text, fontSize: 12.5, fontFamily: fonts.mono, flexShrink: 1 }}>{val}</Text>
            </View>
          ))}
        </View>
        <Text style={{ color: c.dim, fontSize: 10.5, lineHeight: 15 }}>
          {t('값은 로봇과 같은 대역의 제안입니다. 현장 망이면 그 망 관리자에게 받은 값을 넣으세요 — 다른 기기가 쓰는 번호면 둘 다 끊깁니다. 로봇을 다 쓰면 그 망 설정을 DHCP 로 되돌리세요.')}
        </Text>
        <View style={{ flexDirection: 'row', gap: 10 }}>
          {os === 'android' && (
            <Tappable onPress={openWifiSettings} style={[styles.btn, { backgroundColor: c.accent, borderColor: 'transparent' }]}>
              <Text style={{ color: c.onAccent, fontSize: 13, fontWeight: '600' }}>{t('WiFi 설정 열기')}</Text>
            </Tappable>
          )}
          <Tappable onPress={onClose} style={[styles.btn, { backgroundColor: c.elev, borderColor: c.line }]}>
            <Text style={{ color: c.text, fontSize: 13, fontWeight: '600' }}>{t('닫기')}</Text>
          </Tappable>
        </View>
      </LinearGradient>
    </Modal>
  );
}

const styles = StyleSheet.create({
  box: { width: 440, maxWidth: '100%', borderWidth: 1, borderRadius: 18, padding: 18, gap: 12 },
  vals: { borderWidth: 1, paddingHorizontal: 12, paddingVertical: 8, gap: 6 },
  valRow: { flexDirection: 'row', alignItems: 'center', gap: 8 },
  btn: { flex: 1, height: 40, borderRadius: 11, borderWidth: 1, alignItems: 'center', justifyContent: 'center' },
});

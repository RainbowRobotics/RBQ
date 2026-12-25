import { View, Text, Pressable } from 'react-native';
import { router, usePathname } from 'expo-router';
import { t } from '@/lib/i18n';
import { useFeatures } from '@/store/capability';
import { shouldWarnCommonPassword } from '@/lib/robotSecurity';

export function CommonPasswordBanner() {
  const warn = useFeatures((s) => shouldWarnCommonPassword(s.auth) && !s.authWarnClosed);
  const path = usePathname();
  if (!warn || path.startsWith('/settings')) return null;
  return (
    <View pointerEvents="box-none" style={{ position: 'absolute', top: 10, left: 0, right: 0, alignItems: 'center', zIndex: 997 }}>
      <View style={{ flexDirection: 'row', alignItems: 'center', gap: 12, maxWidth: 640, marginHorizontal: 16, paddingVertical: 9, paddingHorizontal: 14,
        backgroundColor: 'rgba(22,27,34,0.94)', borderRadius: 10, borderWidth: 1, borderColor: 'rgba(240,180,41,0.7)' }}>
        <Text style={{ color: '#fff', fontSize: 12.5, fontWeight: '600', flexShrink: 1 }} numberOfLines={2}>
          ⚠ {t('공통 로봇 비밀번호 사용 중 — 이 로봇만의 비밀번호로 바꾸세요')}
        </Text>
        <Pressable onPress={() => router.push({ pathname: '/settings', params: { sec: 'sec' } })} hitSlop={6} accessibilityRole="button">
          <Text style={{ color: '#7cb7ff', fontSize: 12.5, fontWeight: '700' }}>{t('바꾸기')}</Text>
        </Pressable>
        <Pressable onPress={() => useFeatures.getState().closeAuthWarn()} hitSlop={8} accessibilityRole="button" accessibilityLabel={t('닫기')}>
          <Text style={{ color: '#fff', fontSize: 14, fontWeight: '800' }}>✕</Text>
        </Pressable>
      </View>
    </View>
  );
}

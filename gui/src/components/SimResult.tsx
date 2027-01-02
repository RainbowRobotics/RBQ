import { View, Text, StyleSheet, useWindowDimensions } from 'react-native';
import { useTheme } from '@/theme';
import { Modal } from '@/components/ui/overlays';
import { SBtn } from '@/components/panels/settings/common';
import { usePadMenu } from '@/components/BackNav';
import { LEVELS, fmtTime, levelById } from '@/lib/simCourse';
import { levelLabel } from '@/lib/simGame';
import { parMs, type CourseState } from '@/lib/simEngine';
import { t } from '@/lib/i18n';

export function SimResult({ map, result, falls, onNext, onRetry, onLevels, onClose, onRank }: {
  map: string;
  result: NonNullable<CourseState['result']>;
  falls: number;
  onNext: (id: string) => void;
  onRetry: () => void;
  onLevels: () => void;
  onClose: () => void;
  onRank?: () => void;
}) {
  const { c, radius } = useTheme();
  usePadMenu(onClose);
  const width = Math.min(360, useWindowDimensions().width - 24);
  const lv = levelById(map);
  if (!lv) return null;
  const next = LEVELS.find((l) => l.no === lv.no + 1);
  const par = parMs(lv.id);
  return (
    <Modal onClose={onClose}>
      <View style={[styles.box, { width, backgroundColor: c.panel, borderColor: c.line, borderRadius: radius.lg }]}>
        <Text style={{ color: c.muted, fontSize: 13 }}>{levelLabel(lv)} {t(lv.name)}</Text>
        <Text style={{ color: c.amberTx, fontSize: 30, letterSpacing: 4 }}>{'★★★'.slice(0, result.stars)}{'☆☆☆'.slice(result.stars)}</Text>
        <Text style={[styles.time, { color: c.text }]}>{fmtTime(result.ms / 1000)}</Text>
        <Text style={{ color: result.best ? c.greenTx : c.muted, fontSize: 12, fontWeight: '700' }}>
          {result.best ? t('신기록') : ''}{result.best && falls ? ' · ' : ''}{falls ? t('낙하 {n}회').replace('{n}', String(falls)) : ''}
        </Text>
        {par > 0 && result.stars < 3 && (
          <Text style={{ color: c.dim, fontSize: 11 }}>
            {t('★★★ {a} 안에 낙하 없이 · ★★ {b} 안에').replace('{a}', fmtTime((par * 1.15) / 1000)).replace('{b}', fmtTime((par * 1.5) / 1000))}
          </Text>
        )}
        <View style={styles.row}>
          <SBtn kind="ghost" icon="route" label={t('레벨 지도')} onPress={onLevels} />
          <SBtn kind="ghost" icon="recover" label={t('다시')} onPress={onRetry} />
          {onRank && <SBtn kind="ghost" icon="monitor" label={t('순위')} onPress={onRank} />}
          {next && <SBtn kind="primary" icon="next" label={t('다음 판')} onPress={() => onNext(next.id)} />}
        </View>
      </View>
    </Modal>
  );
}

const styles = StyleSheet.create({
  box: { borderWidth: 1, padding: 18, alignItems: 'center', gap: 4 },
  time: { fontSize: 34, fontWeight: '800', fontVariant: ['tabular-nums'] },
  row: { flexDirection: 'row', flexWrap: 'wrap', justifyContent: 'center', gap: 8, marginTop: 12 },
});

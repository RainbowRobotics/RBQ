import { useState } from 'react';
import { View, Text, StyleSheet, useWindowDimensions } from 'react-native';
import { useTheme } from '@/theme';
import { Tappable } from '@/components/anim';
import { Icon } from '@/components/Icon';
import { HTabs } from '@/components/ui/HTabs';
import { Modal } from '@/components/ui/overlays';
import { SBtn } from '@/components/panels/settings/common';
import { usePadMenu } from '@/components/BackNav';
import { CHAPTER_NAMES, LEVELS, fmtTime } from '@/lib/simCourse';
import { isUnlocked, levelLabel, openChapter } from '@/lib/simGame';
import { useSimProgress, selectRecords } from '@/store/simProgress';
import { useDevMode } from '@/store/settings';
import { t } from '@/lib/i18n';
import { simRank } from '@/modules/registry';

const stars3 = (n: number) => '★★★'.slice(0, n) + '☆☆☆'.slice(n);
const GAP = 8;

export function SimLevelMap({ current, onPick, onClose, onSkip, onRank }: {
  current: string;
  onPick: (id: string) => void;
  onClose: () => void;
  onRank?: (id: string) => void;
  onSkip?: () => void;
}) {
  const { c, radius } = useTheme();
  const records = useSimProgress(selectRecords);
  const dev = useDevMode();
  usePadMenu(onClose);
  const Notice = simRank.Notice;
  const width = Math.min(680, useWindowDimensions().width - 24);
  const cardW = Math.floor((width - 2 * 14 - 2 - 4 * GAP) / 5);
  const [picked, setPicked] = useState<number | null>(null);
  const chapter = picked ?? openChapter(LEVELS, records, current);
  const open = (id: string) => isUnlocked(LEVELS, records, id, dev);
  const list = LEVELS.filter((l) => l.chapter === chapter);
  const stars = list.reduce((sum, l) => sum + (records[l.id]?.stars ?? 0), 0);
  return (
    <Modal onClose={onClose}>
      <View style={[styles.box, { width, backgroundColor: c.panel, borderColor: c.line, borderRadius: radius.lg }]}>
        <View style={styles.head}>
          <Text style={{ color: c.text, fontSize: 15, fontWeight: '700' }}>{t('시뮬 레벨')}</Text>
          <Text numberOfLines={1} style={{ color: c.muted, fontSize: 12, flex: 1 }}>{chapter} · {t(CHAPTER_NAMES[chapter - 1])}</Text>
          <Text style={{ color: c.amberTx, fontSize: 12, fontWeight: '700' }}>★ {stars}/{list.length * 3}</Text>
          <Tappable onPress={onClose} accessibilityLabel={t('닫기')} hitSlop={8} style={styles.close}>
            <Icon name="x" size={15} color={c.muted} />
          </Tappable>
        </View>
        {Notice && <Notice />}
        <HTabs
          items={CHAPTER_NAMES.map((_, i) => ({
            key: String(i + 1), label: String(i + 1),
            icon: LEVELS.some((l) => l.chapter === i + 1 && open(l.id)) ? undefined : 'lock' as const,
          }))}
          value={String(chapter)}
          onChange={(k) => setPicked(Number(k))}
        />
        {!!list[0]?.teach && <Text style={{ color: c.muted, fontSize: 12, lineHeight: 16, marginBottom: 8 }}>{t(list[0].teach)}</Text>}
        <View style={styles.grid}>
          {list.map((l) => {
            const rec = records[l.id], locked = !open(l.id), on = l.id === current;
            return (
              <Tappable key={l.id} disabled={locked} onPress={() => onPick(l.id)}
                accessibilityLabel={`${levelLabel(l)} ${t(l.name)}${locked ? ` ${t('잠김')}` : ''}`}
                style={[styles.card, {
                  width: cardW, borderRadius: radius.md, opacity: locked ? 0.45 : 1,
                  borderColor: on ? c.accent : c.line, backgroundColor: on ? c.elev : 'transparent',
                }]}>
                <View style={styles.cardHead}>
                  <Text style={[styles.no, { color: c.text }]}>{levelLabel(l)}</Text>
                  {locked && <Icon name="lock" size={12} color={c.muted} />}
                </View>
                <Text numberOfLines={1} style={{ color: c.muted, fontSize: 11 }}>{t(l.name)}</Text>
                <Text style={{ color: rec?.stars ? c.amberTx : c.dim, fontSize: 13 }}>{stars3(rec?.stars ?? 0)}</Text>
                <Text style={{ color: c.muted, fontSize: 11, fontVariant: ['tabular-nums'] }}>
                  {rec?.skipped ? t('건너뜀') : rec ? fmtTime(rec.bestMs / 1000) : '—'}
                </Text>
              </Tappable>
            );
          })}
        </View>
        <Text style={{ color: c.dim, fontSize: 11, lineHeight: 15, marginTop: 8 }}>
          {t('게이트를 번호 순서대로 모두 지나 결승 발판에 서면 클리어입니다. 떨어지면 마지막으로 지난 게이트에서 다시 시작합니다.')}
        </Text>
        {(onSkip || onRank) && (
          <View style={styles.actions}>
            {onRank && <SBtn kind="ghost" icon="monitor" label={t('순위')} onPress={() => onRank(current)} />}
            {onSkip && <SBtn kind="primary" icon="next" label={t('건너뛰기')} onPress={onSkip} />}
          </View>
        )}
      </View>
    </Modal>
  );
}

const styles = StyleSheet.create({
  box: { borderWidth: 1, padding: 14 },
  head: { flexDirection: 'row', alignItems: 'center', gap: 10 },
  close: { padding: 4 },
  grid: { flexDirection: 'row', flexWrap: 'wrap', gap: GAP },
  card: { borderWidth: 1, paddingHorizontal: 8, paddingVertical: 7, gap: 1 },
  cardHead: { flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between' },
  no: { fontSize: 15, fontWeight: '800', fontVariant: ['tabular-nums'] },
  actions: { flexDirection: 'row', justifyContent: 'flex-end', gap: 8, marginTop: 8 },
});

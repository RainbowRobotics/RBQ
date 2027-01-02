import { useMemo } from 'react';
import { useTheme } from '@/theme';
import { useLang } from '@/store/lang';
import { t } from '@/lib/i18n';
import page from './humanFollowingPage.generated';

export function useHumanFollowingPage(front = false, rawFront = false) {
  const { c, name } = useTheme();
  const lang = useLang(s => s.lang);
  return useMemo(() => {
    const labels = {
      front, rawFront, depth: t('거리 확인 중'), controls: t('보행 제어값'),
      waiting: t('상태 확인 중'), waitCamera: t('전방 영상 준비 중'), found: t('대상 확인됨'),
      searching: t('대상을 찾는 중'), searchPerson: t('사람을 찾는 중'), waitTag: t('태그 신호 대기'),
      checkInput: t('입력 장치를 확인하세요'), input: t('추종 입력'), camera: t('전방 카메라'),
      fm: t('FM 태그'), aoa: t('AOA 태그'), stopToChange: t('추종을 중지하면 방식을 바꿀 수 있습니다.'),
      mode: t('추종 방식'), person: t('사람 인식'), color: t('지정 색상'), apply: t('적용'),
      clear: t('관심영역 초기화'), cancel: t('취소'), details: t('상세 설정 및 진단'), preview: t('전방 영상'),
      fewPixels: t('선택 영역에 색이 너무 적습니다. 색이 선명한 부분을 다시 선택하세요.'),
      mixedColors: t('여러 색이 섞여 있습니다. 한 가지 색만 선택하세요.'),
      drag: t('따라갈 색상을 길게 누른 뒤, 반대쪽 모서리까지 드래그하세요.'),
    };
    const style = `<style>:root{color-scheme:${name};--bg:${c.panel};--panel:${c.panel};--panel-2:${c.panel2};--line:${c.line};--text:${c.text};--muted:${c.muted};--accent:${c.accent};--ok:${c.greenTx};--warn:${c.amberTx};--err:${c.redTx}}</style>`;
    return page.replace('<html lang="ko">', `<html lang="${lang}">`)
      .replace('<!--controller-theme-->', style)
      .replace('id="operator-labels">{}', () => 'id="operator-labels">' + JSON.stringify(labels).replace(/</g, '\\u003c'));
  }, [c, name, lang, front, rawFront]);
}

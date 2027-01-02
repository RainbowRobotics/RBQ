import { useEffect, useRef } from 'react';
import { useHumanFollowingPage } from './useHumanFollowingPage';
import { answerOffer, contentHeight, handleFront, type FollowingViewProps } from './humanFollowingSignal';
import { t } from '@/lib/i18n';

export function HumanFollowingView(props: FollowingViewProps) {
  const { offer, onHeight, front, onState, onFront } = props;
  const page = useHumanFollowingPage(front, props.rawFront);
  const ref = useRef<HTMLIFrameElement>(null);
  useEffect(() => {
    let active = true;
    const receive = async (e: MessageEvent) => {
      const target = ref.current?.contentWindow;
      if (!target || e.source !== target || e.origin !== 'null') return;
      if (handleFront(e.data, { offer, onHeight, front, onState, onFront })) return;
      const height = contentHeight(e.data);
      if (height !== undefined) { onHeight(height); return; }
      const answer = await answerOffer(e.data, offer);
      if (active && answer) target.postMessage(answer, '*');
    };
    window.addEventListener('message', receive);
    return () => { active = false; window.removeEventListener('message', receive); };
  }, [offer, onHeight, front, onState, onFront]);
  return <iframe ref={ref} title={t('사람 추종')} sandbox="allow-scripts" srcDoc={page}
    style={{ flex: 1, width: '100%', height: '100%', border: 0 }} />;
}

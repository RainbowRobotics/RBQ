import { useEffect, useRef } from 'react';
import page from './humanFollowingPage.generated';
import { answerOffer, type Offer } from './humanFollowingSignal';
import { t } from '@/lib/i18n';

export function HumanFollowingView({ offer }: { offer: Offer }) {
  const ref = useRef<HTMLIFrameElement>(null);
  useEffect(() => {
    let active = true;
    const receive = async (e: MessageEvent) => {
      const target = ref.current?.contentWindow;
      if (!target || e.source !== target || e.origin !== 'null') return;
      const answer = await answerOffer(e.data, offer);
      if (active && answer) target.postMessage(answer, '*');
    };
    window.addEventListener('message', receive);
    return () => { active = false; window.removeEventListener('message', receive); };
  }, [offer]);
  return <iframe ref={ref} title={t('사람 추종')} sandbox="allow-scripts" srcDoc={page}
    style={{ flex: 1, width: '100%', height: '100%', border: 0 }} />;
}

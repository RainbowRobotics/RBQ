import { useMemo, useRef } from 'react';
import { WebView } from 'react-native-webview';
import { useHumanFollowingPage } from './useHumanFollowingPage';
import { answerOffer, contentHeight, handleFront, type FollowingViewProps } from './humanFollowingSignal';

export function HumanFollowingView(props: FollowingViewProps) {
  const { offer, onHeight, front, onState, onFront } = props;
  const page = useHumanFollowingPage(front, props.rawFront);
  const source = useMemo(() => ({ html: page }), [page]);
  const ref = useRef<WebView>(null);
  return <WebView ref={ref} source={source} style={{ flex: 1, ...(front && { backgroundColor: 'transparent' }) }}
    originWhitelist={['*']} allowFileAccess={false} setSupportMultipleWindows={false}
    onShouldStartLoadWithRequest={r => r.url === 'about:blank' || r.url.startsWith('data:text/html')}
    onMessage={async e => {
      let data: unknown;
      try { data = JSON.parse(e.nativeEvent.data); } catch { return; }
      if (handleFront(data, { offer, onHeight, front, onState, onFront })) return;
      const height = contentHeight(data);
      if (height !== undefined) { onHeight(height); return; }
      const answer = await answerOffer(data, offer);
      if (answer) ref.current?.injectJavaScript(`window.humanFollowingAnswer(${JSON.stringify(answer)});true;`);
    }} />;
}

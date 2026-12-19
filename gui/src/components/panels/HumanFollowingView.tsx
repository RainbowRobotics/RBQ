import { useRef } from 'react';
import { WebView } from 'react-native-webview';
import page from './humanFollowingPage.generated';
import { answerOffer, type Offer } from './humanFollowingSignal';

const source = { html: page };
export function HumanFollowingView({ offer }: { offer: Offer }) {
  const ref = useRef<WebView>(null);
  return <WebView ref={ref} source={source} style={{ flex: 1 }}
    originWhitelist={['*']} allowFileAccess={false} setSupportMultipleWindows={false}
    onShouldStartLoadWithRequest={r => r.url === 'about:blank' || r.url.startsWith('data:text/html')}
    onMessage={async e => {
      let data: unknown;
      try { data = JSON.parse(e.nativeEvent.data); } catch { return; }
      const answer = await answerOffer(data, offer);
      if (answer) ref.current?.injectJavaScript(`window.humanFollowingAnswer(${JSON.stringify(answer)});true;`);
    }} />;
}

import { createElement, useEffect, useState } from 'react';
import { View, Text, ActivityIndicator, StyleSheet } from 'react-native';
import { fetchRobotMedia, mediaTicket } from '@/lib/robotMedia.web';
import type { MediaKind } from '@/lib/rest';
import { useRobot } from '@/store/robot';
import { humanSize } from '@/lib/media';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

export function MediaVideo({ kind, path, size }: { kind: MediaKind; path: string; size: number }) {
  const ip = useRobot((s) => s.ip);
  const [url, setUrl] = useState<string | null>(null);
  const [got, setGot] = useState(0);
  const [err, setErr] = useState<string | null>(null);
  useEffect(() => {
    let alive = true;
    let made: string | null = null;
    const ctl = new AbortController();
    setUrl(null); setGot(0); setErr(null);
    (async () => {
      try {
        const direct = await mediaTicket(kind, path);
        if (!alive) return;
        if (direct) { setUrl(direct); return; }
        const blob = await fetchRobotMedia(ip, kind, path, { signal: ctl.signal, type: 'video/mp4', onProgress: (n) => { if (alive) setGot(n); } });
        if (!alive) return;
        made = URL.createObjectURL(blob);
        setUrl(made);
      } catch (e) {
        if (alive) setErr(restErrorText(e) || t('오류'));
      }
    })();
    return () => { alive = false; ctl.abort(); if (made) URL.revokeObjectURL(made); };
  }, [ip, kind, path]);

  if (err) return <View style={styles.box}><Text style={styles.msg}>{t('영상을 가져오지 못했습니다')} — {err}</Text></View>;
  if (!url) {
    const pct = size > 0 ? Math.min(100, Math.round((got / size) * 100)) : 0;
    return (
      <View style={styles.box}>
        <ActivityIndicator color="#fff" />
        <Text style={styles.msg}>{t('영상 받는 중…')} {humanSize(got)} / {humanSize(size)} ({pct}%)</Text>
      </View>
    );
  }
  return createElement('video', {
    src: url, controls: true, autoPlay: true, playsInline: true,
    onError: () => setErr(t('재생할 수 없는 파일이거나 연결이 끊겼습니다')),
    style: { width: '100%', height: '100%', objectFit: 'contain', background: '#000' },
  });
}

const styles = StyleSheet.create({
  box: { position: 'absolute', top: 0, left: 0, right: 0, bottom: 0, alignItems: 'center', justifyContent: 'center', gap: 8 },
  msg: { color: '#fff', fontSize: 12 },
});

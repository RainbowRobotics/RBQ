import { useCallback, useEffect, useRef, useState } from 'react';
import { useIsFocused } from 'expo-router';
import { isDemo } from '@/lib/demoFlag';
import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import { robotAuth, reportAuthFailure } from '@/lib/auth';
import { streamerBase } from '@/lib/endpoints';
import { robotFetch } from '@/lib/rest';
import { t } from '@/lib/i18n';
import { Desc } from './settings/common';
import { HumanFollowingView } from './HumanFollowingView';

function Session({ ip }: { ip: string }) {
  const [clientId] = useState(() => `hf-${Date.now()}-${Math.random().toString(36).slice(2)}`);
  const attempted = useRef(false);
  const base = streamerBase(ip);
  const token = useSettings(s => s.webrtcToken) ?? '';
  const offer = useCallback(async (sdp: string): Promise<string> => {
    attempted.current = true;
    const auth = robotAuth();
    const response = await robotFetch(base + '/api/debug/offer', {
      method: 'POST', headers: { ...auth, 'Content-Type': 'application/json' },
      body: JSON.stringify({ clientId, token, sdp }),
    });
    if (response.status === 401) reportAuthFailure(undefined, false, auth);
    if (response.status === 404) throw Error(t('Streamer에서 Vision Debug를 켜세요.'));
    if (!response.ok) throw Error(`Streamer HTTP ${response.status}`);
    const answer = await response.json();
    if (typeof answer.sdp !== 'string' || !answer.sdp) throw Error(t('영상 연결에 실패했습니다.'));
    return answer.sdp;
  }, [base, clientId, token]);
  useEffect(() => {
    const auth = robotAuth();
    return () => {
      if (attempted.current) void robotFetch(base + '/api/debug/hangup', {
        method: 'POST', headers: { ...auth, 'Content-Type': 'application/json' },
        body: JSON.stringify({ clientId, token }),
      }, 1500).catch(() => {});
    };
  }, [base, clientId, token]);
  return <HumanFollowingView offer={offer} />;
}

export function HumanFollowingPanel() {
  const focused = useIsFocused();
  const ip = useRobot(s => s.ip);
  const visionIp = useRobot(s => s.visionIp);
  const conn = useRobot(s => s.conn);
  const via = useRobot(s => s.via);
  if (!focused) return null;
  if (isDemo() || conn !== 'connected' || via !== 'direct') return <Desc>{t('로봇 Wi-Fi 또는 유선으로 직접 연결하세요.')}</Desc>;
  return <Session key={ip + '/' + visionIp} ip={ip} />;
}

import { useCallback, useEffect, useRef, useState } from 'react';
import Svg, { Circle, Path, Rect } from 'react-native-svg';
import { Icon } from '@/components/Icon';
import { streamerCommand } from '@/lib/commandBus';
import { Animated, Easing, StyleSheet, Text, View } from 'react-native';
import { useTheme } from '@/theme';
import { useLang } from '@/store/lang';
import { useIsFocused } from 'expo-router';
import { isDemo } from '@/lib/demoFlag';
import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';
import { useSettings } from '@/store/settings';
import { robotAuth, reportAuthFailure } from '@/lib/auth';
import { streamerBase } from '@/lib/endpoints';
import { robotFetch } from '@/lib/rest';
import { t } from '@/lib/i18n';
import { Desc } from './settings/common';
import { followingAppRunning, HumanFollowingControls } from './HumanFollowingControls';
import { displayFrontState, type FrontState } from './humanFollowingSignal';
import { HumanFollowingView } from './HumanFollowingView';

type Surface = Pick<import('./humanFollowingSignal').FollowingViewProps, 'front' | 'rawFront' | 'onFront' | 'onState'>;
function Session({ ip, ...surface }: { ip: string } & Surface) {
  const [clientId] = useState(() => `hf-${Date.now()}-${Math.random().toString(36).slice(2)}`);
  const [height, setHeight] = useState(100);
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
  return <View style={surface.front ? StyleSheet.absoluteFill : { height, flexShrink: 1, minHeight: 0 }}>
    <HumanFollowingView {...surface} offer={offer} onHeight={setHeight} />
  </View>;
}

export function HumanFollowingFront() {
  const { name } = useTheme();
  const lang = useLang(s => s.lang);
  const ip = useRobot(s => s.ip);
  const visionIp = useRobot(s => s.visionIp);
  return <Front key={JSON.stringify([ip, visionIp, name, lang])} ip={ip} />;
}

function Front({ ip }: { ip: string }) {
  const { radius, fonts } = useTheme();
  const [state, setState] = useState<FrontState>();
  const observe = useCallback((next: FrontState) => setState(prev => displayFrontState(prev, next)), []);
  const [size, setSize] = useState({ width: 0, height: 0 });
  const [geometry, setGeometry] = useState<'normal' | 'registration' | 'unavailable'>('unavailable');
  const geometryOk = geometry === 'normal';
  const rawFront = geometry === 'registration';
  useEffect(() => {
    let active = true, busy = false, last = 0;
    const check = async () => {
      if (Date.now() - last > 1500) setGeometry('unavailable');
      if (busy) return;
      busy = true;
      try {
        const reply = await streamerCommand('GET', '/api/vision/stream/live');
        if (active) {
          last = Date.now();
          if (reply?.id !== 1) setGeometry('unavailable');
          else if (!('frontOverlay' in reply)) setGeometry('registration');
          else setGeometry(reply.frontOverlay === true ? 'normal' : 'unavailable');
        }
      } catch { if (active) setGeometry('unavailable'); }
      finally { busy = false; }
    };
    void check();
    const timer = setInterval(check, 600);
    return () => { active = false; clearInterval(timer); };
  }, [ip]);
  const box = geometryOk && !state?.image ? state?.overlay.box : undefined;

  const { width, height } = size;
  const message = state?.drag && geometry === 'unavailable' ? t('일반 전방 영상에서 색상을 선택하세요.') : state?.label;
  const stroke = (!state?.drag || state.overlay.approved) ? '#00db55' : '#ffbd28';
  const person = !!box && !state?.drag;
  const [outlineOpacity] = useState(() => new Animated.Value(1));
  const missRemainingMs = person ? state?.overlay.missRemainingMs : undefined;
  useEffect(() => {
    outlineOpacity.setValue(1);
    if (missRemainingMs === undefined) return;
    const duration = Math.min(150, missRemainingMs);
    const fade = Animated.timing(outlineOpacity, { toValue: 0, delay: missRemainingMs - duration,
      duration, easing: Easing.linear, useNativeDriver: false });
    fade.start();
    return () => fade.stop();
  }, [missRemainingMs, outlineOpacity]);
  const left = (box?.[0] ?? 0) * width, top = (box?.[1] ?? 0) * height;
  const right = (box?.[2] ?? 0) * width, bottom = (box?.[3] ?? 0) * height;
  const arm = Math.min(18, (right - left) / 3, (bottom - top) / 3);
  const corners = [
    `M${left},${top + arm} v${-arm} h${arm}`, `M${right - arm},${top} h${arm} v${arm}`,
    `M${right},${bottom - arm} v${arm} h${-arm}`, `M${left + arm},${bottom} h${-arm} v${-arm}`,
  ].join(' ');
  return <>
    <View style={StyleSheet.absoluteFill} pointerEvents="none" onLayout={e => setSize(e.nativeEvent.layout)}>
      {box && width > 0 && <Animated.View style={{ opacity: person && missRemainingMs !== undefined ? outlineOpacity : 1 }}>
        <Svg width={width} height={height}>
          {person ? <>
            <Path d={corners} fill="none" stroke="#18242c" strokeWidth={5} strokeLinecap="round" strokeLinejoin="round" />
            <Path d={corners} fill="none" stroke={stroke} strokeWidth={2.5} strokeLinecap="round" strokeLinejoin="round" />
          </> : <>
            <Rect x={left} y={top} width={right-left} height={bottom-top} rx={3} fill="none" stroke="#18242c" strokeWidth={4} />
            <Rect x={left} y={top} width={right-left} height={bottom-top} rx={3} fill="none" stroke={stroke} strokeWidth={2} />
          </>}
          {!!state?.color && <Circle cx={Math.max(7, Math.min(width-7,box[0]*width))}
            cy={Math.max(7, Math.min(height-7,box[1]*height))} r={5} fill={state.color} stroke="white" strokeWidth={2} />}
        </Svg>
      </Animated.View>}

    </View>
    <View style={[StyleSheet.absoluteFill, { opacity: (geometryOk || rawFront) && state?.image ? 1 : 0 }]} pointerEvents={(geometryOk || (rawFront && state?.image)) && state?.drag ? 'auto' : 'none'}>
      <Session key={geometry === 'registration' ? 'registration' : 'live'} ip={ip} front rawFront={rawFront} onState={observe} />
    </View>
    {!!message && <View pointerEvents="none" style={[styles.hint, { borderRadius: radius.md }]}>
      {state?.color && !box
        ? <View style={[styles.swatch, { backgroundColor: state.color }]} />
        : <Icon name="track" size={16} color="#FBBA16" />}
      <Text style={[styles.hintText, { fontFamily: fonts.ui }]}>{message}</Text>
    </View>}
  </>;
}

const styles = StyleSheet.create({
  hint: { position: 'absolute', bottom: '18%', alignSelf: 'center', maxWidth: '70%',
    flexDirection: 'row', alignItems: 'center', gap: 8, paddingHorizontal: 12, paddingVertical: 7,
    backgroundColor: 'rgba(0,0,0,0.7)', borderWidth: 1, borderColor: 'rgba(255,255,255,0.4)' },
  hintText: { flexShrink: 1, color: '#fff', fontWeight: '600', fontSize: 13 },
  swatch: { width: 12, height: 12, borderRadius: 6, borderColor: '#fff', borderWidth: 1 },
});

export function HumanFollowingPanel({ onFront }: { onFront: () => void }) {
  const { name } = useTheme();
  const lang = useLang(s => s.lang);
  const focused = useIsFocused();
  const running = useTelemetry(followingAppRunning);
  const ip = useRobot(s => s.ip);
  const visionIp = useRobot(s => s.visionIp);
  const conn = useRobot(s => s.conn);
  const via = useRobot(s => s.via);
  if (!focused) return null;
  if (isDemo() || conn !== 'connected' || via !== 'direct') return <Desc>{t('로봇 Wi-Fi 또는 유선으로 직접 연결하세요.')}</Desc>;
  return <>
    <HumanFollowingControls key={ip} control="app" />
    {running === true && <Session key={JSON.stringify([ip, visionIp, name, lang])} ip={ip} onFront={onFront} />}
  </>;
}

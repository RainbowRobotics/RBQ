import { useEffect, useRef, useState } from 'react';
import { View, Text, StyleSheet, useWindowDimensions } from 'react-native';
import { useSafeAreaInsets } from 'react-native-safe-area-context';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { Tappable } from '@/components/anim';
import { Popover } from '@/components/ui/overlays';
import { Segmented } from '@/components/ui/controls';
import { useRobot } from '@/store/robot';
import { useSettings } from '@/store/settings';
import { connection } from '@/lib/connection';
import { actions } from '@/lib/rest';
import { slamCmd, slamStart, setSlamResult, useSlamnav, useSlamnavSession, useSlamUi } from '@/lib/slamnav';
import { useViewport } from '@/store/viewport';
import { useAvailableSources } from '@/lib/visionSources';
import { railAnchor } from '@/components/control/ToolRail';
import { t } from '@/lib/i18n';
import { slam as slamExt, type SlamGroup as Group } from '@/modules/registry';
import { useDeviceToggles } from '@/store/deviceToggles';
import { useTelemetry } from '@/store/telemetry';
import { slamLidarNotReady } from '@/lib/visionProgramStates';
import { notify } from '@/components/DoneToast';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { slamAnnotSave } from '@/lib/slamEdit';
import { restErrorText } from '@/lib/errorText';

const GAIT_STANDING = 1;
const ERROR_SHOW_MS = 10000;


export function SlamModal({ onClose }: { onClose: () => void }) {
  const { c, radius } = useTheme();
  const setVpKey = useViewport((v) => v.setKey);
  const mapSourceReady = useAvailableSources().some((v) => v.key === 'slam');
  const ip = useRobot((s) => s.ip);
  const accessLevel = useSettings((s) => s.accessLevel);
  const slamVerIdx = useSettings((s) => s.slamVersion);
  const variant = slamExt.variants.find((v) => v.slamVersion === slamVerIdx);
  const version = variant?.key ?? 'default';
  const setVersion = (key: string) => {
    const next = slamExt.variants.find((v) => v.key === key)?.slamVersion ?? 0;
    if (key !== version) useSettings.getState().setSlamVersion(next);
  };
  useSlamnavSession(true);
  const st = useSlamUi();
  const link = useSlamnav((s) => s.link);
  const lastError = useSlamnav((s) => s.lastError);
  const lastLog = useSlamnav((s) => s.lastLog);
  const lidarWait = useTelemetry((s) => slamLidarNotReady(s.visionPrograms));
  const follow = useDeviceToggles((s) => s.slamFollow);
  const mapView = useDeviceToggles((s) => s.slamView);
  const setView = (v: Partial<{ slamFollow: boolean; slamView: '2d' | '3d' }>) => {
    useDeviceToggles.setState(v);
    if (mapSourceReady) setVpKey('slam');
  };

  const switchedRef = useRef(false);
  useEffect(() => {
    if (mapSourceReady && !switchedRef.current) { switchedRef.current = true; setVpKey('slam'); }
  }, [mapSourceReady, setVpKey]);

  useEffect(() => { actions.visionProgram(ip, 5, true).catch(() => {}); }, [ip]);

  const hlc = (on: boolean) => actions.gamepadExternal(ip, on).catch((e) => notify(`${t('외부 조종 (SLAM·SDK)')} — ${restErrorText(e)}`, 'warn'));
  const walkIfStanding = () => { if (useRobot.getState().robot?.gait_id === GAIT_STANDING) connection.sendMotion('walk', true); };

  const view: Group = { title: 'View', rows: [
    { label: '2D', active: mapView === '2d', onPress: () => setView({ slamView: '2d' }) },
    { label: '3D', active: mapView === '3d', onPress: () => setView({ slamView: '3d' }) },
    { label: `Follow ${follow ? 'ON' : 'OFF'}`, active: follow, onPress: () => setView({ slamFollow: !follow }) },
  ] };
  const annotStart = async () => {
    if (!st?.annotationMode && !(await slamCmd('/api/mode', { mode: 'ANNOTATION' }))) return;
    slamCmd('/api/annot/quick', { on: !st?.quickAnnotation }, () => { setSlamResult({ annotationSaved: false }); hlc(false); walkIfStanding(); });
  };
  const annotSave = () => slamAnnotSave(() => setSlamResult({ annotationSaved: true }));
  const [askClear, setAskClear] = useState(false);
  const groups: Group[] = variant ? variant.groups({ st, hlc, view }) : [
    view,
    { title: t('맵핑 · Mapping'), minLevel: 2, rows: [
      { label: 'Start', active: st?.mapBuilding, onPress: () => {
        slamCmd('/api/map/build', {}, () => { setSlamResult({ mapSaved: false, mapReloaded: false }); hlc(false); walkIfStanding(); });
      } },
      { label: 'Stop', onPress: () => slamCmd('/api/map/stop') },
      { label: 'Save', active: st?.mapSaved, onPress: () => slamCmd('/api/map/save', {}, () => setSlamResult({ mapSaved: true })) },
      { label: 'Reload', active: st?.mapReloaded, onPress: () => slamCmd('/api/map/reload', {}, () => setSlamResult({ mapReloaded: true })) },
    ] },
    { title: t('경로 지정 · Annotate'), minLevel: 2, rows: [
      { label: 'Clear', onPress: () => setAskClear(true) },
      { label: 'Start', active: st?.annotationMode || st?.quickAnnotation, onPress: () => { annotStart(); } },
      { label: 'Save', active: st?.annotationSaved, onPress: () => { annotSave(); } },
    ] },
    { title: t('경로 주행 · Navigation'), minLevel: 2, rows: [
      { label: t('일정 시작'), note: t('순찰 모드: 끝 지점 → 첫 지점'), active: st?.driveStarted, onPress: () => {
        slamStart('/api/route/start', () => { setSlamResult({ route: 'start' }); hlc(true); walkIfStanding(); });
      } },
      { label: t('기지 복귀'), note: t('순찰 모드: 첫 지점 → 끝 지점'), active: st?.autoTravel, onPress: () => {
        slamStart('/api/route/return', () => { setSlamResult({ route: 'return' }); hlc(true); walkIfStanding(); });
      } },
      { label: 'Stop', onPress: () => { slamCmd('/api/estop'); hlc(false); } },
    ] },
    ...slamExt.coreGroups.map((g) => g(st)),
  ];
  const linkText = st ? t('로봇 상태 연동')
    : link === 'unsupported' ? t('이 로봇 소프트웨어는 원격에서 SLAM 을 지원하지 않습니다 — 로봇을 업데이트하세요')
    : lidarWait ? t('LiDAR 준비 안 됨')
    : link === 'retrying' ? t('SLAMNAV 응답 없음 — 다시 연결하는 중')
    : link === 'off' ? t('로봇 연결 전')
    : t('SLAMNAV 연결 중…');
  const showError = !!lastError && Date.now() - lastError.at < ERROR_SHOW_MS;

  const { height: winH } = useWindowDimensions();
  const insets = useSafeAreaInsets();
  const [openGroup, setOpenGroup] = useState<string | null>(null);
  const pos = { ...railAnchor(winH, 'right', insets.right), width: 250 };
  return (
    <Popover onClose={onClose} style={pos}>
        <View style={styles.popH}>
          <Icon name="route" size={13} color={c.accent2} />
          <Text style={{ fontSize: 12, fontWeight: '700', color: c.text }}>{t('SLAM / 내비')}</Text>
        </View>
        <Text style={{ color: st ? c.accent2 : c.dim, fontSize: 9, marginBottom: showError || lastLog ? 3 : 8 }}>
          {linkText}
        </Text>
        {showError && (
          <Text style={{ color: c.redTx, fontSize: 9, marginBottom: 3 }} numberOfLines={2}>
            {t('명령 실패')}: {lastError?.error}
          </Text>
        )}
        {lastLog && (
          <Text style={{ color: c.dim, fontSize: 9, marginBottom: 8 }} numberOfLines={2}>{lastLog.text}</Text>
        )}
        {slamExt.variants.length > 0 && (
          <>
            <Segmented options={[{ key: 'default', label: slamExt.defaultLabel }, ...slamExt.variants.map((v) => ({ key: v.key, label: v.label }))]}
              value={version} onChange={setVersion} />
            <View style={{ height: 10 }} />
          </>
        )}
        <Tappable disabled={!mapSourceReady} onPress={() => setVpKey('slam')}
          style={[styles.mapLink, {
            borderColor: c.line, borderRadius: radius.md, backgroundColor: c.elev,
            opacity: mapSourceReady ? 1 : 0.45,
          }]}>
          <Icon name="route" size={13} color={c.accent2} />
          <Text style={{ color: c.text, fontSize: 11, fontWeight: '700' }}>
            {mapSourceReady ? t('맵을 화면에 크게 보기') : t('맵 뷰 없음 — LiDAR 미감지')}
          </Text>
        </Tappable>
        {variant?.estop && (
          <Tappable onPress={() => { slamCmd('/api/estop'); hlc(false); }}
            style={[styles.estop, { borderRadius: radius.md, borderColor: c.dangerLine, backgroundColor: 'rgba(231,51,28,0.12)' }]}>
            <Icon name="estop" size={14} color={c.redbright} />
            <Text style={{ color: c.redTx, fontSize: 11, fontWeight: '700' }}>SLAM E-STOP</Text>
          </Tappable>
        )}
        {accessLevel < 2 && (
          <Text style={{ color: c.dim, fontSize: 9, lineHeight: 13, marginBottom: 10 }}>
            {t('맵핑·경로·주행은 개발자 모드(2단계)부터 — 설정에서 전환')}
          </Text>
        )}
        {openGroup === null ? (
          groups.filter((g) => accessLevel >= (g.minLevel ?? 1)).map((g) => (
            <Tappable key={g.title} onPress={() => setOpenGroup(g.title)}
              style={[styles.gHead, { borderColor: c.line, borderRadius: radius.sm, backgroundColor: c.elev }]}>
              <Text style={{ color: c.text, fontSize: 10.5, fontWeight: '700', flex: 1 }}>{g.title.toUpperCase()}</Text>
              <Text style={{ color: c.dim, fontSize: 11 }}>{'\u203a'}</Text>
            </Tappable>
          ))
        ) : (
          <>
            <Tappable onPress={() => setOpenGroup(null)}
              style={[styles.gHead, { borderColor: c.line, borderRadius: radius.sm, backgroundColor: c.elev, marginBottom: 8 }]}>
              <Text style={{ color: c.accent2, fontSize: 11, fontWeight: '700', marginRight: 6 }}>{'\u2039'}</Text>
              <Text style={{ color: c.text, fontSize: 10.5, fontWeight: '700', flex: 1 }}>{openGroup.toUpperCase()}</Text>
            </Tappable>
            <View style={styles.rows}>
              {(groups.find((g) => g.title === openGroup)?.rows ?? []).map((r) => (
                <Tappable key={r.label} disabled={r.disabled} onPress={r.onPress}
                  style={[styles.btn, {
                    borderRadius: radius.sm, opacity: r.disabled ? 0.4 : 1,
                    backgroundColor: r.active ? 'rgba(77,156,245,0.12)' : c.elev,
                    borderColor: r.active ? 'rgba(77,156,245,0.5)' : c.line,
                  }]}>
                  <Text style={{ color: r.active ? c.accent2 : c.text, fontSize: 10.5, fontWeight: '600' }}>{r.label}</Text>
                  {r.note && <Text style={{ color: c.dim, fontSize: 8 }}>{r.note}</Text>}
                </Tappable>
              ))}
            </View>
          </>
        )}
      {askClear && (
        <ConfirmModal title={t('경로 노드 전체 삭제')} message={t('이 맵의 경로 노드와 링크를 모두 지웁니다.')}
          confirmLabel={t('전체 삭제')} onClose={() => setAskClear(false)}
          onConfirm={() => { setAskClear(false); slamCmd('/api/annot/clear', {}, () => { setSlamResult({ annotationSaved: false }); notify(t('주석을 지웠습니다')); }); }} />
      )}
    </Popover>
  );
}

const styles = StyleSheet.create({
  popH: { flexDirection: 'row', alignItems: 'center', gap: 7, marginBottom: 3 },
  mapLink: { flexDirection: 'row', alignItems: 'center', justifyContent: 'center', gap: 7, height: 34, borderWidth: 1, marginBottom: 10 },
  gHead: { flexDirection: 'row', alignItems: 'center', height: 30, paddingHorizontal: 9, borderWidth: 1, marginBottom: 6 },
  rows: { flexDirection: 'row', flexWrap: 'wrap', gap: 7 },
  btn: { minHeight: 30, paddingHorizontal: 12, paddingVertical: 5, borderWidth: 1, alignItems: 'center', justifyContent: 'center' },
  estop: { flexDirection: 'row', alignItems: 'center', justifyContent: 'center', gap: 6, height: 34, borderWidth: 1, marginBottom: 10 },
});

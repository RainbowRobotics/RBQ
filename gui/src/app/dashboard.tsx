import { useCallback, useEffect, useState } from 'react';
import { useFocusEffect, useRouter } from 'expo-router';
import { View, Text, StyleSheet, ScrollView, useWindowDimensions } from 'react-native';
import { useTheme } from '@/theme';
import { Screen } from '@/components/Screen';
import { HubHeader } from '@/components/hub/HubHeader';
import { Icon } from '@/components/Icon';
import { Tappable } from '@/components/anim';
import { notify } from '@/components/DoneToast';
import { useRobot } from '@/store/robot';
import { useRobots, SIM_SERIAL } from '@/store/robots';
import { useTelemetry } from '@/store/telemetry';
import { useSettings } from '@/store/settings';
import { rest, actions, HttpError, type PayloadResp } from '@/lib/rest';
import { useNotMine } from '@/lib/spectating';
import { useTripPoll } from '@/lib/useTripPoll';
import { Bar, Card, CardGrid, KV, NUM, SRow, SubHead, bootAt, ds, uptime } from '@/components/dashboard/cards';
import { StateTables } from '@/components/StateTables';
import { dashboardRows, dashboardCards, staffTools, type DashboardRow, type DashboardCard } from '@/modules/registry';
import { RobotSerialDialog } from '@/components/dashboard/RobotSerialDialog';
import { webrtcClient } from '@/lib/webrtcClient';
import { resolveEndpoints } from '@/lib/resolveEndpoints';
import { AttitudeDial } from '@/components/AttitudeDial';
import { t } from '@/lib/i18n';
import { getLang } from '@/store/lang';
import { GAIT_NAMES, gaitIdName } from '@/lib/gaitNames';
import { wheelGaitName } from '@/lib/wheelGait';
import { useFeatureCanFd, useFeatureWheel } from '@/store/capability';
import { usePduFd } from '@/components/panels/FdPowerPanel';
import { useDashType } from '@/lib/dashType';
import { diskTemp } from '@/lib/diskTemp';
import { packBattery } from '@/lib/robotState';
import { healthRows, type HealthRow } from '@/lib/health';
import { restErrorText } from '@/lib/errorText';
import { useHasArm } from '@/store/capability';
import { tempLimits } from '@/components/dashboard/RpcPerf';
import { CameraBasicCheckModal } from '@/components/CameraCheckModals';
import { GpsDataModal } from '@/components/dashboard/GpsDataModal';

const deg = (r: number) => (r * 180) / Math.PI;

function ExtRow({ row }: { row: DashboardRow }) {
  const visible = row.useVisible();
  const ok = row.useOk();
  return visible ? <SRow nm={row.label} ok={ok} offText={t('미감지')} /> : null;
}

function ExtCard({ card, i }: { card: DashboardCard; i: number }) {
  const { c } = useTheme();
  const ty = useDashType();
  const d = card.useData();
  if (!d) return null;
  return (
    <Card i={i} icon={card.icon} title={d.title}
      badge={d.live ? { kind: 'ok', text: 'LIVE' } : { kind: 'chg', text: t('신호 없음') }}>
      {d.rows.length ? d.rows.map(([k, v]) => <KV key={k} k={k} v={v} />) : (
        <Text style={{ color: c.muted, fontSize: ty.caption, fontWeight: '500', lineHeight: ty.caption * 1.45 }}>
          {d.empty}
        </Text>
      )}
    </Card>
  );
}

const DEV = { PTZ: 15, CCTV: 34 } as const;

export default function Dashboard() {
  const ty = useDashType();
  const winW = useWindowDimensions().width;
  const { c } = useTheme();
  const router = useRouter();
  const accessLevel = useSettings((s) => s.accessLevel);
  const gyroEnabled = useSettings((s) => s.gyroWidgetEnabled);
  const [camModal, setCamModal] = useState<'live' | 'settings' | null>(null);
  const [gpsOpen, setGpsOpen] = useState(false);
  const robot = useRobot((s) => s.robot);
  const robotHealth = useRobot((s) => s.health);
  const pc = useRobot((s) => s.pc);
  const trip = useRobot((s) => s.trip);
  useTripPoll();
  const battPct = useRobot((s) => s.battPct);
  const battV = useRobot((s) => s.battV);
  const ip = useRobot((s) => s.ip);
  const visionIp = useRobot((s) => s.visionIp);
  const motionConn = useTelemetry((s) => s.motionConn);
  const tel = useTelemetry((s) => s.robot);
  const armShown = useHasArm() && (tel?.joints?.length ?? 0) > 12;
  const equip = useRobot((s) => s.robot?.equipment);
  const sensors = useTelemetry((s) => s.sensors);
  const devices = useTelemetry((s) => s.devices);
  const conn = useRobot((s) => s.conn);
  const [serial, setSerial] = useState('');
  const staff = staffTools.useOn();
  const [serialEdit, setSerialEdit] = useState(false);
  useEffect(() => {
    if (conn !== 'connected') { setSerial(''); return; }
    let dead = false;
    rest.serialNumber(ip)
      .then((r) => { if (!dead) setSerial(r.serial_number || ''); })
      .catch(() => { if (!dead) setSerial(''); });
    return () => { dead = true; };
  }, [conn, ip]);
  const [pay, setPay] = useState<PayloadResp['payload'] | null>(null);
  const [slots, setSlots] = useState<{ on: number; all: number } | null>(null);
  const notMine = useNotMine();
  useEffect(() => { if (notMine) { setCamModal(null); setSerialEdit(false); } }, [notMine]);
  const sim = useRobots((s) => s.currentSerial) === SIM_SERIAL;
  const payLocked = notMine || sim;
  const mini = [styles.mini, { backgroundColor: c.elev, borderColor: c.line, opacity: notMine ? 0.45 : 1 }];
  useFocusEffect(useCallback(() => {
    rest.payload(ip).then((r) => {
      setPay(r.total ?? r.payload);
      setSlots(r.slots ? { on: r.slots.filter((s) => Math.abs(s.mass_kg) > 1e-6).length, all: r.slots.length } : null);
    }).catch(() => {});
  }, [ip]));
  useEffect(() => { if (conn === 'connected' && ip) webrtcClient.ensureConnected(resolveEndpoints(ip, visionIp).vision); }, [conn, ip, visionIp]);
  const [cpuAll, setCpuAll] = useState<number | null>(null);
  const [npuPct, setNpuPct] = useState<number | null>(null);
  const [gpuPct, setGpuPct] = useState<number | null>(null);
  const [pwr, setPwr] = useState<{ w: number; limit: number } | null>(null);
  const [tempWarn, setTempWarn] = useState(tempLimits(null).high);
  useEffect(() => {
    if (conn !== 'connected') return;
    let dead = false, busy = false;
    const pull = () => {
      const p = useRobot.getState().pc;
      if (busy || p?.boot_time_unix == null || p.uptime_s == null) return;
      busy = true;
      rest.systemStats(ip, p.boot_time_unix + p.uptime_s - 5)
        .then((r) => {
          if (dead) return;
          const s = r.samples[r.samples.length - 1];
          setCpuAll(s ? Math.round(s.cpu) : null);
          setNpuPct(s?.npu ? Math.round(s.npu.busy) : null);
          setGpuPct(s?.gpu ? Math.round(s.gpu.busy) : null);
          setPwr(s?.pw.pkg != null && r.layout.power_limit_w ? { w: s.pw.pkg, limit: r.layout.power_limit_w } : null);
          setTempWarn(tempLimits(r.layout).high);
        })
        .catch((e) => { if (dead) return; setCpuAll(null); setNpuPct(null); setGpuPct(null); setPwr(null); if (e instanceof HttpError && e.status === 404) clearInterval(id); })
        .finally(() => { busy = false; });
    };
    const id = setInterval(pull, 2000);
    pull();
    return () => { dead = true; clearInterval(id); setCpuAll(null); setNpuPct(null); setGpuPct(null); setPwr(null); };
  }, [conn, ip]);
  const [diskPct, setDiskPct] = useState<number | null>(null);
  const [diskT, setDiskT] = useState<ReturnType<typeof diskTemp>>(null);
  useEffect(() => {
    if (conn !== 'connected') return;
    let dead = false;
    let id: ReturnType<typeof setTimeout> | undefined;
    const pull = () => rest.systemInfo(ip).then((r) => {
      if (dead) return;
      const d = r.disks?.find((x) => x.mount === '/');
      setDiskPct(d && d.total_kb > 0 ? Math.round((100 * (d.total_kb - d.avail_kb)) / d.total_kb) : null);
      setDiskT(diskTemp(d));
      id = setTimeout(pull, 20_000);
    }).catch((e) => { if (!dead && !(e instanceof HttpError && e.status === 404)) id = setTimeout(pull, 5000); });
    pull();
    return () => { dead = true; clearTimeout(id); setDiskPct(null); setDiskT(null); };
  }, [conn, ip]);
  const [gpsSeen, setGpsSeen] = useState(false);
  useEffect(() => {
    if (conn !== 'connected') return;
    let dead = false;
    let id: ReturnType<typeof setTimeout> | undefined;
    const pull = () => rest.gps(ip).then((r) => {
      if (dead) return;
      if (Object.keys(r.sentences ?? {}).length) setGpsSeen(true);
      else id = setTimeout(pull, 5000);
    }).catch((e) => { if (!dead && !(e instanceof HttpError && e.status === 404)) id = setTimeout(pull, 5000); });
    pull();
    return () => { dead = true; clearTimeout(id); setGpsSeen(false); };
  }, [conn, ip]);

  const motionBadge = (motionConn === 'connected' ? { kind: 'ok', text: 'LIVE' }
    : motionConn === 'connecting' ? { kind: 'chg', text: t('연결중') } : { kind: 'warn', text: t('끊김') }) as { kind: 'ok' | 'warn' | 'chg'; text: string };

  const canFd = useFeatureCanFd();
  const pduFd = usePduFd(canFd);
  const wheel = useFeatureWheel() ? wheelGaitName(tel?.gaitId) : null;
  const gaitText = !tel ? '—' : !wheel && !GAIT_NAMES[tel.gaitId] ? gaitIdName(tel.gaitId)
    : `${wheel ? (getLang() === 'en' ? wheel.en : wheel.ko) : gaitIdName(tel.gaitId)} (${tel.gaitId})`;

  const memPct = pc ? Math.round(pc.mem_used_pct) : 0;
  const km = (mm?: number) => mm == null ? '—' : `${(mm / 1000).toFixed(1)} m`;

  const battNoData = battPct == null;
  const battCrit = !battNoData && battPct < 10 && battV < 47;
  const battBadge = (battNoData ? { kind: 'chg', text: t('신호 없음') }
    : battCrit ? { kind: 'warn', text: t('저전압 위험 — 즉시 충전') }
    : battPct < 15 ? { kind: 'warn', text: t('부족') } : { kind: 'ok', text: t('정상') }) as { kind: 'ok' | 'warn' | 'chg'; text: string };
  const imuOff = robot?.imu_connected === false;
  const packs = canFd ? packBattery(tel?.battery) : null;
  const battText = packs && (packs.left != null || packs.right != null)
    ? [packs.left, packs.right].map((v) => (v == null ? '-' : `${v}%`)).join('  ') : `${battPct}%`;
  const alerts: HealthRow[] = robotHealth ? healthRows(robotHealth.findings, accessLevel) : [
    ...(tel?.isFall ? [{ key: 'fall', severity: 'fault' as const, text: `${t('낙상')} · FALL` }] : []),
    ...(battBadge.kind === 'warn' ? [{ key: 'batt', severity: battCrit ? 'fault' as const : 'warn' as const, text: `${t('배터리')} · ${battBadge.text}` }] : []),
  ];
  const alertBadge: { kind: 'ok' | 'warn' | 'chg'; text: string } = conn !== 'connected' ? { kind: 'chg', text: t('신호 없음') }
    : !alerts.length ? { kind: 'ok', text: t('정상') }
    : { kind: 'warn', text: alerts.length === 1 ? t('경고 1건') : t('경고 {n}건').replace('{n}', String(alerts.length)) };
  const noRow = (id: string) => !sensors?.some((x) => x.name === id);
  const noBottom = [0, 1, 2, 3].filter((n) => noRow(`BT${n}`));
  const missingCams = !sensors ? [] : [noRow('FT0') && t('전방 카메라'), noRow('RR0') && t('후방 카메라'),
    noBottom.length > 0 && `${t('배면 카메라')} ${noBottom.join('·')}`].filter(Boolean);

  const power = (
    <Card key="power" i={0} icon="battery" title={t('배터리 · 전원')}
      badge={battNoData ? battBadge : { kind: battBadge.kind, text: battBadge.kind === 'warn' ? `${battText} · ${battBadge.text}` : battText }}>
    <StateTables bare sections={['pdu']} fd={pduFd} />
  </Card>
  );
  const posture = (
    <Card key="posture" i={2} icon="pulse" title={t('자세·보행')} badge={motionBadge}>
    <View style={{ flexDirection: 'row', alignItems: 'center', gap: 12, marginBottom: 6 }}>
      {gyroEnabled && (
        <AttitudeDial size={84}
          roll={tel ? deg(tel.imu.rpy[0]) : 0} pitch={tel ? deg(tel.imu.rpy[1]) : 0}
          colors={{ sky: c.accent, ground: c.amber, line: c.text, cross: c.brand, border: c.line }} />
      )}
      <View style={{ flex: 1 }}>
        <KV k={t('높이')} v={tel ? `${tel.worldPos[2].toFixed(2)} m` : '—'} />
        <KV k={t('보행')} v={gaitText} />
        <KV k={t('낙상')} v={tel ? (tel.isFall ? 'FALL' : t('정상')) : '—'} tone={tel?.isFall ? 'red' : 'green'} />
        <SRow nm="IMU" ok={!imuOff && !!robot?.imu} offText={imuOff ? t('미감지') : undefined} fault />
        <SRow nm="CAN" ok={!!robot?.can_bus} />
        <SRow nm="FindPose" ok={!!robot?.find_pose} />
        <SRow nm="Control" ok={!!robot?.control_started} />
      </View>
    </View>
    <StateTables bare sections={['imu']}
      imuFooter={
        <Tappable disabled={notMine} onPress={() => router.push('/maintenance?sec=cal')} style={[mini, { alignSelf: 'flex-start', marginTop: 0 }]}>
          <Icon name="anchor" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('IMU 캘리브레이션 ▸')}</Text>
        </Tappable>
      } />
  </Card>
  );
  const vision = (
    <Card key="vision" i={3} icon="camera" title={t('비전 센서')}>
    <StateTables bare sections={['vision']} />
    {missingCams.length > 0 && <KV k={t('미감지')} v={missingCams.join(', ')} />}
    <View style={[styles.spread, { flexWrap: 'wrap', paddingTop: 10 }]}>
      <Tappable disabled={notMine} onPress={() => setCamModal('live')} style={mini}>
        <Icon name="camera" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('카메라 실시간 화면 ▸')}</Text>
      </Tappable>
      <Tappable disabled={notMine} onPress={() => setCamModal('settings')} style={mini}>
        <Icon name="gear" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('카메라 설정 ▸')}</Text>
      </Tappable>
      {gpsSeen && (
        <Tappable disabled={notMine} onPress={() => setGpsOpen(true)} style={mini}>
          <Icon name="route" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('GPS 데이터 ▸')}</Text>
        </Tappable>
      )}
    </View>
    {camModal && <CameraBasicCheckModal initial={camModal} onClose={() => setCamModal(null)} />}
    {gpsOpen && <GpsDataModal onClose={() => setGpsOpen(false)} />}
  </Card>
  );
  const joints = (
    <Card key="joints" i={1} icon="pulse" wide title={t('관절')}>
    <StateTables bare sections={['joint']} />
  </Card>
  );
  const arm = armShown && (
    <Card key="arm" i={4} icon="hand" wide title={t('로봇팔')}>
    <StateTables bare sections={['arm']} />
  </Card>
  );
  const rpc = (
    <Card key="rpc" i={2} icon="cpu" title={t('로봇 PC')}>
    <Bar label="CPU" temp={pc ? { text: `${Math.round(pc.cpu_temp_c)} °C`, hot: pc.cpu_temp_c >= tempWarn } : null} note={pc?.cpu_throttled ? t('스로틀 발생') : undefined} pct={cpuAll ?? 0} warn={(cpuAll ?? 0) >= 80} val={cpuAll != null ? `${cpuAll}%` : '—'} />
    {npuPct != null && <Bar label="NPU" pct={npuPct} val={`${npuPct}%`} />}
    {gpuPct != null && <Bar label="GPU" pct={gpuPct} val={`${gpuPct}%`} />}
    <Bar label="RAM" pct={memPct} val={pc ? `${memPct}%` : '—'} />
    <Bar label="SSD" temp={diskT} pct={diskPct ?? 0} warn={(diskPct ?? 0) >= 90} val={diskPct != null ? `${diskPct}%` : '—'} />
    {pwr && <Bar label="PWR" pct={Math.min(100, (100 * pwr.w) / pwr.limit)} val={`${pwr.w.toFixed(1)} W`} />}
    <KV k={t('마지막 부팅')} v={bootAt(pc?.boot_time_unix)} />
    <KV k={t('가동 시간')} v={uptime(pc?.uptime_s)} />
  </Card>
  );
  const payload = (
    <Card key="payload" i={4} icon="box" title={t('페이로드')}>
    {slots ? <KV k={t('장착 슬롯')} v={`${slots.on} / ${slots.all}`} /> : null}
    <KV k={t('총 질량')} v={pay ? `${pay.mass_kg.toFixed(1)} kg` : '—'} />
    <KV k={t('무게중심 X')} v={pay ? `${pay.center_of_mass.x_m.toFixed(2)} m` : '—'} />
    <KV k={t('무게중심 Y')} v={pay ? `${pay.center_of_mass.y_m.toFixed(2)} m` : '—'} />
    <KV k={t('무게중심 Z')} v={pay ? `${pay.center_of_mass.z_m.toFixed(2)} m` : '—'} />
    {equip?.ids.length ? <KV k={t('등록 안 된 장비')} v={equip.ids.join(' · ')} tone={equip.stand_block ? 'red' : 'amber'} /> : null}
    {equip?.stand_block && !tel?.isStanding
      ? <KV k={t('기립')} v={equip.stand_block === 'option' ? t('막힘 — 옵션 확인') : t('막힘 — 무게 입력 필요')} tone="red" /> : null}
    <SRow nm={t('로봇팔')} ok={!!tel?.attached.arm} offText={t('미감지')} />
    <SRow nm="PTZ" ok={!!devices?.[DEV.PTZ]?.connected} offText={t('미감지')} />
    {dashboardRows.map((r) => <ExtRow key={r.key} row={r} />)}
    <Tappable disabled={payLocked} onPress={() => router.push('/settings?sec=pay')}
      style={[styles.mini, { alignSelf: 'flex-start', marginTop: 8, backgroundColor: c.elev, borderColor: c.line, opacity: payLocked ? 0.45 : 1 }]}>
      <Icon name="box" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('페이로드 설정 ▸')}</Text>
    </Tappable>
  </Card>
  );
  const system = (
    <Card key="system" i={5} icon="pulse" title={t('시스템')} badge={alertBadge}>
    <View style={ds.kv}>
      <Text style={{ color: c.muted, fontSize: ty.body, fontWeight: '500' }}>{t('로봇 S/N')}</Text>
      <View style={{ flexDirection: 'row', alignItems: 'center', gap: 8 }}>
        <Text style={{ color: c.text, fontSize: ty.body, fontWeight: '600' }}>{serial || '—'}</Text>
        {staff && conn === 'connected' && (
          <Tappable disabled={notMine} onPress={() => setSerialEdit(true)} accessibilityLabel="edit serial number" style={mini}>
            <Icon name="tag" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('변경')}</Text>
          </Tappable>
        )}
      </View>
    </View>
    {serialEdit && <RobotSerialDialog ip={ip} current={serial} onSaved={setSerial} onClose={() => setSerialEdit(false)} />}
    {alerts.map((a) => {
      const to = notMine ? undefined : a.to, col = a.severity === 'fault' ? c.redTx : c.amberTx;
      return (
        <Tappable key={a.key} disabled={!to} onPress={() => { if (to) router.push(to); }} style={styles.alert}>
          <Icon name="warn" size={14} color={col} />
          <Text style={{ color: col, fontSize: ty.body, fontWeight: '700', flexShrink: 1 }}>{to ? `${a.text} ▸` : a.text}</Text>
        </Tappable>
      );
    })}
    <SubHead text={t('주행거리 (TRIP)')} />
    <View style={{ flexDirection: 'row', gap: 12 }}>
      <View style={{ flex: 1 }}>
        {([['Total', trip?.total], ['Trip A', trip?.tripA], ['Trip B', trip?.tripB]] as const).map(([nm, v]) => (
          <View key={nm} style={[styles.tripRow, { flexDirection: 'row', justifyContent: 'space-between', alignItems: 'center' }]}>
            <Text style={{ color: c.muted, fontSize: ty.body, fontWeight: '500' }}>{nm}</Text>
            <Text style={NUM(ty.body, c.text, '600')}>{km(v?.distance_mm)}</Text>
          </View>
        ))}
      </View>
      <View>
        <View style={styles.tripRow} />
        {(['A', 'B'] as const).map((id) => (
          <View key={id} style={[styles.tripRow, { justifyContent: 'center' }]}>
            <Tappable disabled={notMine} accessibilityLabel={`reset trip ${id}`} style={mini}
              onPress={() => actions.tripReset(ip, id).catch((e) => notify(`Trip ${id} ${t('리셋')} — ${restErrorText(e)}`, 'warn'))}>
              <Icon name="recover" size={13} color={c.muted} /><Text style={{ color: c.text, fontSize: ty.button, fontWeight: '600' }}>{t('리셋')}</Text>
            </Tappable>
          </View>
        ))}
      </View>
    </View>
  </Card>
  );
  const ext = dashboardCards.map((cd, n) => <ExtCard key={cd.key} card={cd} i={6 + n} />);

  return (
    <Screen>
      <HubHeader title={t('대시보드')} />
      <ScrollView style={{ flex: 1 }} showsVerticalScrollIndicator={false} contentContainerStyle={[styles.page, notMine && styles.viewOnly]}>
        <CardGrid.Provider value>
          {winW >= 1400 ? (
            <View style={styles.cols}>
              <View style={[styles.col, { flex: 1.1 }]}>{power}{system}</View>
              <View style={[styles.col, { flex: 1.5 }]}>{joints}{vision}{arm}</View>
              <View style={[styles.col, { flex: 0.95 }]}>{posture}{rpc}{payload}{ext}</View>
            </View>
          ) : winW >= 700 ? (
            <>
              <View style={styles.cols}>
                <View style={[styles.col, { flex: 1 }]}>{system}{power}</View>
                <View style={[styles.col, { flex: 1 }]}>{posture}{rpc}{payload}</View>
              </View>
              {joints}{vision}{arm}{ext}
            </>
          ) : <>{power}{posture}{system}{rpc}{vision}{joints}{arm}{payload}{ext}</>}
        </CardGrid.Provider>
      </ScrollView>
    </Screen>
  );
}

const styles = StyleSheet.create({
  page: { padding: 15, gap: 13 },
  viewOnly: { pointerEvents: 'none' },
  alert: { flexDirection: 'row', alignItems: 'center', gap: 6, paddingVertical: 4 },
  cols: { flexDirection: 'row', alignItems: 'flex-start', gap: 13 },
  col: { minWidth: 0, gap: 13 },
  tripRow: { height: 32 },
  spread: { flexDirection: 'row', gap: 8, marginTop: 'auto' },
  mini: { flexDirection: 'row', alignItems: 'center', gap: 5, height: 28, paddingHorizontal: 11, borderRadius: 7, borderWidth: 1 },
});

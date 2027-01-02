import { useEffect, useRef, useState } from 'react';
import { View, Text, StyleSheet, ScrollView } from 'react-native';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { Tappable } from '@/components/anim';
import { Card, KV, TV, Bar, SubHead, Divider, NUM, bootAt, ds, uptime } from '@/components/dashboard/cards';
import { RpcPerf, tempLimits, useSystemStats } from '@/components/dashboard/RpcPerf';
import { useRobot } from '@/store/robot';
import { rest, HttpError } from '@/lib/rest';
import type { SystemInfo, SystemNic } from '@/types/robot';
import { useCompactH } from '@/lib/layout';
import { useDashType } from '@/lib/dashType';
import { diskTemp } from '@/lib/diskTemp';
import { t } from '@/lib/i18n';

export function RpcPanel() {
  const { c, radius } = useTheme();
  const compact = useCompactH();
  const ty = useDashType();
  const pc = useRobot((s) => s.pc);
  const ip = useRobot((s) => s.ip);
  const conn = useRobot((s) => s.conn);
  const rpcStats = useSystemStats(ip, conn, true);
  const [sys, setSys] = useState<SystemInfo | 'old' | null>(null);
  const nicPrev = useRef<{ at: number; bytes: Record<string, [number, number]> } | null>(null);
  const [nicRate, setNicRate] = useState<Record<string, [number, number]>>({});
  const [nicOpen, setNicOpen] = useState<Record<string, boolean>>({});
  const [sysVer, setSysVer] = useState<{ version: string; system?: string } | null>(null);
  useEffect(() => {
    if (conn !== 'connected') return;
    let dead = false;
    const pull = () => rest.systemInfo(ip)
      .then((r) => {
        if (dead) return;
        setSys(r);
        const at = Date.now();
        const bytes: Record<string, [number, number]> = {};
        for (const nic of r.interfaces ?? []) {
          if (nic.rx_bytes != null && nic.tx_bytes != null) bytes[nic.name] = [nic.rx_bytes, nic.tx_bytes];
        }
        const prev = nicPrev.current;
        const rate: Record<string, [number, number]> = {};
        if (prev && at > prev.at) {
          const dt = (at - prev.at) / 1000;
          for (const name of Object.keys(bytes)) {
            const cur = bytes[name];
            const p = prev.bytes[name];
            if (p && cur[0] >= p[0] && cur[1] >= p[1]) rate[name] = [((cur[0] - p[0]) * 8) / dt, ((cur[1] - p[1]) * 8) / dt];
          }
        }
        nicPrev.current = { at, bytes };
        setNicRate(rate);
      })
      .catch((e) => { if (!dead && e instanceof HttpError && e.status === 404) setSys('old'); });
    pull();
    rest.version(ip).then((r) => { if (!dead) setSysVer(r); }).catch(() => {});
    const id = setInterval(pull, 5000);
    return () => { dead = true; clearInterval(id); nicPrev.current = null; };
  }, [conn, ip]);
  const [procOpen, setProcOpen] = useState<Record<string, boolean>>({});
  const [procSort, setProcSort] = useState<'cpu' | 'mem'>('cpu');
  const [bootsOpen, setBootsOpen] = useState(false);
  const [boots, setBoots] = useState<number[] | null>(null);
  const toggleBoots = () => {
    const open = !bootsOpen;
    setBootsOpen(open);
    if (!open) return;
    setBoots(null);
    rest.systemBoots(ip)
      .then((r) => setBoots(r.boots.map((b) => b.boot_unix).reverse()))
      .catch(() => setBoots([]));
  };

  const si = sys && sys !== 'old' ? sys : null;
  const gb = (kb: number) => `${(kb / 1048576).toFixed(1)} GB`;
  const bps = (b: number) => (b >= 1e6 ? `${(b / 1e6).toFixed(1)} Mb/s` : `${(b / 1e3).toFixed(0)} kb/s`);
  const bytesTxt = (b: number) => (b >= 1e9 ? `${(b / 1e9).toFixed(2)} GB` : `${(b / 1e6).toFixed(1)} MB`);
  const num = (n?: number) => (n ?? 0).toLocaleString('en-US');
  const mbit = (b: number) => (b >= 1e6 ? `${b / 1e6} Mbit/s` : `${b / 1e3} kbit/s`);
  const canTone = (st: string) => (st === 'ERROR-ACTIVE' ? 'green' : st === 'BUS-OFF' ? 'red' : st.startsWith('ERROR-') ? 'amber' : undefined);
  const roles = si?.cpu_roles;
  const statsNow = rpcStats.all[rpcStats.all.length - 1];
  const roleCores: { label: string; v?: number }[] = roles
    ? ([['daemon', roles.daemon, 0], ['task', roles.task, 1], ['can', roles.can, 2], ['comm', roles.comm, 3],
        ['irq', roles.irq, -1], ['heightmap', roles.heightmap, -1]] as [string, number, number][])
      .filter(([, n]) => n >= 0)
      .map(([nm, n, i]) => ({ label: `CPU${n} ${nm}`, v: statsNow?.core[n] ?? (i >= 0 ? pc?.cpu_core_usage?.[i] : undefined) }))
    : [0, 1, 2, 3].map((i) => ({ label: `Core ${i + 1}`, v: pc?.cpu_core_usage?.[i] }));
  const memUsedKb = pc ? pc.mem_total_kb - pc.mem_available_kb : 0;
  const procs = [...(pc?.processes ?? [])].sort((a, b) => (procSort === 'cpu' ? b.cpu_pct - a.cpu_pct : b.mem_rss_kb - a.mem_rss_kb));
  const root = si?.disks?.find((d) => d.mount === '/');
  const usedPct = (d: { total_kb: number; avail_kb: number }) => (d.total_kb > 0 ? Math.round((100 * (d.total_kb - d.avail_kb)) / d.total_kb) : 0);
  const toggle = (k: string) => setProcOpen((o) => ({ ...o, [k]: !o[k] }));
  const caret = (k: string) => (procOpen[k] ? '▾' : '▸');
  const nicHealth = (nic: SystemNic) => {
    const rxBad = (nic.rx_errors ?? 0) + (nic.rx_fifo_errors ?? 0) + (nic.rx_frame_errors ?? 0) > 0;
    const txBad = (nic.tx_errors ?? 0) + (nic.tx_fifo_errors ?? 0) + (nic.tx_carrier_errors ?? 0) + (nic.collisions ?? 0) > 0;
    const berrBad = (nic.can?.berr_tx ?? 0) + (nic.can?.berr_rx ?? 0) > 0;
    const busTone = (nic.can?.bus_off ?? 0) > 0 ? 'red' as const
      : (nic.can?.error_passive ?? 0) + (nic.can?.bus_error ?? 0) > 0 ? 'amber' as const : undefined;
    const canBad = nic.state === 'up' && !!nic.can && canTone(nic.can.state) !== 'green';
    return { rxBad, txBad, berrBad, busTone, now: berrBad || canBad, past: rxBad || txBad || !!busTone };
  };
  const badNics = (si?.interfaces ?? []).filter((n) => nicHealth(n).now).map((n) => n.name);
  const issues: { text: string; red?: boolean }[] = [
    ...(pc?.cpu_throttled ? [{ text: t('스로틀 발생'), red: true }] : pc && pc.cpu_temp_c >= tempLimits(rpcStats.lay).high ? [{ text: `${t('고온')} ${pc.cpu_temp_c.toFixed(0)} °C` }] : []),
    ...(si?.disks ?? []).filter((d) => usedPct(d) >= 90).map((d) => ({ text: `${d.mount === '/' ? 'SSD' : d.mount} ${usedPct(d)}%` })),
    ...(si && !si.realtime ? [{ text: t('비 RT 커널') }] : []),
    ...(si?.bios && si.bios.settings.length > 0 && !si.bios.ok ? [{ text: `BIOS ${t('확인 필요')}` }] : []),
    ...(si?.os?.includes('24.04') ? si.accel ?? [] : []).filter((a) => !a.ok).map((a) => ({ text: `${a.name} ${t('드라이버')}: ${t('설치 필요')}` })),
    ...(badNics.length ? [{ text: `${t('네트워크 오류')}: ${badNics.join(', ')}` }] : []),
  ];
  const statusBar = (
    <View style={[styles.rpcStatus, { backgroundColor: c.cardA, borderColor: c.line, borderRadius: radius.lg }]}>
      {!pc && !si ? <Text style={{ color: c.muted, fontSize: ty.body, fontWeight: '600' }}>{t('신호 없음')}</Text>
        : issues.length === 0 && !si ? <Text style={{ color: c.muted, fontSize: ty.body, fontWeight: '600' }}>—</Text>
        : issues.length === 0 ? (
          <View style={styles.rpcChip}>
            <View style={[ds.sDot, { backgroundColor: c.green }]} />
            <Text style={{ color: c.greenTx2, fontSize: ty.body, fontWeight: '700' }}>{t('모두 정상')}</Text>
          </View>
        ) : issues.map((x) => (
          <View key={x.text} style={styles.rpcChip}>
            <Icon name="warn" size={14} color={x.red ? c.redTx : c.amberTx} />
            <Text style={{ color: x.red ? c.redTx : c.amberTx, fontSize: ty.body, fontWeight: '700' }}>{x.text}</Text>
          </View>
        ))}
      <Text style={[NUM(ty.body, c.muted, '500'), { marginLeft: 'auto' }]}>
        {[sysVer?.version, si?.realtime ? 'PREEMPT_RT' : '', `${t('가동 시간')} ${uptime(pc?.uptime_s)}`].filter(Boolean).join('  ·  ')}
      </Text>
    </View>
  );
  const cards = (
    <>
        <Card i={0} icon="cpu" title={t('시스템')}>
          {sys === 'old' && (
            <Text style={{ color: c.muted, fontSize: ty.caption, fontWeight: '500', marginBottom: 6, lineHeight: ty.caption * 1.45 }}>
              {t('로봇 소프트웨어가 구버전이라 PC 정보(호스트·CPU·디스크·네트워크)를 보내지 않습니다. 실시간 값만 보입니다.')}
            </Text>
          )}
          {rpcStats.old && <KV k={t('온도')} v={pc ? `${pc.cpu_temp_c.toFixed(1)} °C` : '—'} />}
          <Tappable onPress={() => toggle('host')}>
            <TV k={t('로봇 소프트웨어')} v={`${sysVer?.version ?? '—'}  ${caret('host')}`} />
          </Tappable>
          {procOpen.host && (
            <View style={{ paddingLeft: 12 }}>
              <TV k={t('호스트 이름')} v={si?.hostname} />
              <TV k={t('아키텍처')} v={si?.arch} />
              <TV k={t('패키지 계열')} v={sysVer?.system} />
            </View>
          )}
          <TV k="OS" v={si?.os} />
          <TV k={t('커널')} v={si?.kernel} />
          <Tappable onPress={toggleBoots}>
            <KV k={t('마지막 부팅')} v={`${bootAt(pc?.boot_time_unix)}  ${bootsOpen ? '▾' : '▸'}`} />
          </Tappable>
          {bootsOpen && (
            <View style={{ paddingLeft: 12, maxHeight: 180 }}>
              <ScrollView nestedScrollEnabled>
                {boots == null
                  ? <Text style={{ color: c.muted, fontSize: ty.body }}>…</Text>
                  : boots.length === 0
                    ? <Text style={{ color: c.muted, fontSize: ty.body }}>—</Text>
                    : boots.map((b, i) => <Text key={i} style={NUM(ty.body, c.text, '500')}>{bootAt(b)}</Text>)}
              </ScrollView>
            </View>
          )}
          <Tappable onPress={() => toggle('info')}>
            <KV k={t('코어')} v={`${si?.cpu_count != null ? String(si.cpu_count) : '—'}  ${caret('info')}`} />
          </Tappable>
          {procOpen.info && (
            <View style={{ paddingLeft: 12 }}>
              <TV k={t('모델')} v={si?.cpu_model} />
              <TV k={t('격리 코어')} v={si ? (si.cpu_isolated || t('없음')) : undefined} />
              <KV k={t('클럭')} v={si?.cpu_mhz != null ? `${si.cpu_mhz}${si.cpu_max_mhz ? ` / ${si.cpu_max_mhz}` : ''} MHz` : '—'} />
              <KV k={t('부하 (1/5/15분)')} v={si?.load_avg ? si.load_avg.map((x) => x.toFixed(2)).join(' / ') : '—'} />
              {si?.throttle_count != null && <KV k={t('스로틀 누적')} v={`${(si.throttle_count / 1000).toFixed(1)} s`} tone={si.throttle_count > 0 ? 'amber' : undefined} />}
            </View>
          )}
          {si?.bios && (
            <Tappable onPress={() => setProcOpen((o) => ({ ...o, bios: !o.bios }))}>
              <KV k="BIOS" v={`${si.bios.version}  ${procOpen.bios ? '▾' : '▸'}`}
                tone={si.bios.settings.length === 0 ? undefined : si.bios.ok ? 'green' : 'amber'} />
            </Tappable>
          )}
          {si?.bios && procOpen.bios && (
            <View style={{ paddingLeft: 12 }}>
              <TV k={t('보드')} v={`${si.bios.board} · ${si.bios.date}`} />
              {si.bios.settings.length === 0
                ? <TV k={t('CPU 설정')} v={t('이 BIOS 는 읽을 맵이 없습니다')} />
                : si.bios.settings.map((x) => {
                  if (x.value != null) {
                    return <KV key={x.name} k={x.name} v={x.on ? x.value : `${x.value} → ${t('필요')}: ${x.want_value ?? ''}`}
                      tone={x.on ? undefined : 'amber'} />;
                  }
                  const eff = x.shown && x.on;
                  const good = eff === x.want_on;
                  const val = !x.shown ? `${t('꺼짐')} (${t('숨김')})` : x.on ? t('켜짐') : t('꺼짐');
                  return <KV key={x.name} k={x.name} v={good ? val : `${val} → ${t('필요')}: ${x.want_on ? t('켜짐') : t('꺼짐')}`}
                    tone={good ? undefined : 'amber'} />;
                })}
            </View>
          )}
          {si?.accel?.map((a) => {
            const open = !!procOpen[a.name], ver = (v: string) => v.split('-')[0];
            return (
              <View key={a.name}>
                <Tappable onPress={() => setProcOpen((o) => ({ ...o, [a.name]: !open }))}>
                  <KV k={`${a.name} ${t('드라이버')}`} v={`${a.ok ? ver(a.packages[0].version) : t('설치 필요')}  ${open ? '▾' : '▸'}`} tone={a.ok ? 'green' : 'amber'} />
                </Tappable>
                {open && (
                  <View style={{ paddingLeft: 12 }}>
                    <KV k={t('커널 드라이버')} v={a.kernel || t('없음')} tone={a.kernel ? undefined : 'amber'} />
                    {!!a.firmware && <KV k={t('펌웨어')} v={a.firmware} />}
                    {a.packages.map((p) => <KV key={p.name} k={p.name} v={p.version ? ver(p.version) : t('없음')} tone={p.version ? undefined : 'amber'} />)}
                    {!a.ok && <TV k={t('설치')} v={t('로봇 PC 에서 scripts/pc_setting/1.bash 다시 실행 (Ubuntu 24.04)')} tone="amber" />}
                  </View>
                )}
              </View>
            );
          })}
          <SubHead text={t('메모리 · 저장장치')} />
          <Bar label="RAM" pct={pc ? Math.round(pc.mem_used_pct) : 0} val={pc ? `${gb(memUsedKb)} / ${gb(pc.mem_total_kb)}` : '—'} />
          {pc && pc.swap_total_kb > 0 && <Bar label={t('스왑')} pct={Math.round(pc.swap_used_pct)} warn={pc.swap_used_pct >= 50} val={`${gb(pc.swap_used_kb)} / ${gb(pc.swap_total_kb)}`} />}
          {si?.disks?.filter((d) => d.mount === '/' || usedPct(d) >= 90).map((d) => (
            <Bar key={d.mount} label={d.mount === '/' ? 'SSD' : d.mount} temp={d.mount === '/' ? diskTemp(d) : null} pct={usedPct(d)} warn={usedPct(d) >= 90}
              val={`${gb(d.total_kb - d.avail_kb)} / ${gb(d.total_kb)}`} />
          ))}
        </Card>

        <Card i={1} icon="pulse" title={t('프로그램')}>
          <View style={ds.kv}>
            <Text style={{ color: c.muted, fontSize: ty.label, fontWeight: '700' }}>{t('이름')}</Text>
            <View style={{ flexDirection: 'row' }}>
              {([['cpu', 'CPU'], ['mem', t('메모리')]] as const).map(([k, label]) => (
                <Tappable key={k} onPress={() => setProcSort(k)} style={{ width: 90 }}>
                  <Text style={{ color: procSort === k ? c.accent2 : c.muted, fontSize: ty.label, fontWeight: '700', textAlign: 'right' }}>{`${label}${procSort === k ? ' ▾' : ''}`}</Text>
                </Tappable>
              ))}
            </View>
          </View>
          {procs.length === 0 && <Text style={{ color: c.muted, fontSize: ty.body }}>—</Text>}
          {(procOpen.procs ? procs : procs.slice(0, 10)).map((p) => (
            <View key={p.pid} style={ds.kv}>
              <Text numberOfLines={1} style={{ color: c.text, fontSize: ty.body, fontWeight: '500', flexShrink: 1 }}>{p.name}</Text>
              <View style={{ flexDirection: 'row' }}>
                <Text style={[NUM(ty.body, c.text, '600'), styles.procVal]}>{`${p.cpu_pct.toFixed(1)}%`}</Text>
                <Text style={[NUM(ty.body, c.text, '600'), styles.procVal]}>{`${(p.mem_rss_kb / 1024).toFixed(0)} MB`}</Text>
              </View>
            </View>
          ))}
          {procs.length > 10 && (
            <Tappable onPress={() => toggle('procs')}>
              <Text style={{ color: c.accent2, fontSize: ty.body, fontWeight: '600', paddingVertical: 4 }}>{procOpen.procs ? t('접기') : `${t('더 보기')} (${procs.length - 10})`}</Text>
            </Tappable>
          )}
          <SubHead text={t('역할 코어 사용률')} />
          {roleCores.map(({ label, v }) => (
            <Bar key={label} label={label} pct={v != null ? Math.max(0, Math.min(100, v)) : 0} val={v != null ? `${v.toFixed(1)}%` : '—'} warn={v != null && v >= 90} />
          ))}
        </Card>

        <Card i={2} icon="box" title={t('네트워크')}>
          {si?.interfaces?.length ? si.interfaces.map((nic, n) => {
            const open = !!nicOpen[nic.name];
            const { rxBad, txBad, berrBad, busTone, now, past } = nicHealth(nic);
            const bad = now || past;
            const up = nic.state === 'up';
            const rate = nicRate[nic.name];
            const main = !up ? t('연결 안 됨') : nic.can ? `${nic.can.state}${nic.can.ctrlmode?.includes('FD') ? ' · FD' : ''}` : nic.ipv4.join(', ') || '—';
            const sub = up ? [nic.speed_mbps != null ? `${nic.speed_mbps} Mb/s` : '', nic.duplex === 'half' ? t('반이중') : '', nic.wifi_signal_dbm != null ? `${nic.wifi_signal_dbm} dBm` : '',
              rate ? `↓ ${bps(rate[0])} · ↑ ${bps(rate[1])}` : ''].filter(Boolean).join(' · ') : '';
            const weak = nic.duplex === 'half' || (nic.wifi_signal_dbm != null && nic.wifi_signal_dbm < -75);
            return (
            <View key={nic.name}>
              {n > 0 && <Divider />}
              <Tappable onPress={() => setNicOpen((o) => ({ ...o, [nic.name]: !open }))}>
                <View style={[ds.sRow, { alignItems: 'baseline' }]}>
                  <View style={[ds.sDot, { alignSelf: 'center', backgroundColor: !up ? c.dim : bad ? c.amber : c.green }]} />
                  <Text style={{ color: up ? c.text : c.dim, fontSize: ty.body, fontWeight: '600' }}>{`${nic.name}${nic.wireless ? ' (WiFi)' : ''}`}</Text>
                  <Text style={[NUM(ty.body, !up ? c.dim : nic.can ? (canTone(nic.can.state) === 'green' ? c.greenTx2 : canTone(nic.can.state) === 'red' ? c.redTx : c.amberTx) : c.text, '600'), { flex: 1, textAlign: 'right' }]}>{`${main}  ${open ? '▾' : '▸'}`}</Text>
                </View>
                {(!!sub || bad) && (
                  <View style={[ds.kv, { paddingLeft: 16 }]}>
                    <Text style={{ color: c.amberTx, fontSize: ty.caption, fontWeight: '600' }}>{now ? t('오류 있음') : past ? t('부팅 후 오류 있음') : ''}</Text>
                    <Text style={NUM(ty.caption, weak ? c.amberTx : c.muted, '500')}>{sub}</Text>
                  </View>
                )}
              </Tappable>
              {open && (
                <View style={{ paddingLeft: 12 }}>
                  {nic.can && (
                    <>
                      {nic.can.bitrate != null && (
                        <TV k={t('비트레이트')} v={`${mbit(nic.can.bitrate)} (${nic.can.sample_point})${nic.can.dbitrate ? ` · ${t('데이터')} ${mbit(nic.can.dbitrate)} (${nic.can.dsample_point})` : ''}`} />
                      )}
                      {nic.can.berr_tx != null && (
                        <KV k={t('에러 카운터')} v={`TX ${nic.can.berr_tx} · RX ${nic.can.berr_rx ?? 0}`} tone={berrBad ? 'amber' : undefined} />
                      )}
                      {nic.can.bus_error != null && (
                        <TV k={t('버스 이벤트')} v={`bus-errors ${num(nic.can.bus_error)} · arbit-lost ${num(nic.can.arbitration_lost)} · error-warn ${num(nic.can.error_warning)} · error-pass ${num(nic.can.error_passive)} · bus-off ${num(nic.can.bus_off)} · re-started ${num(nic.can.restarts)}`}
                          tone={busTone} />
                      )}
                      {nic.can.restart_ms != null && (
                        <KV k={t('자동 재시작')} v={nic.can.restart_ms > 0 ? `${nic.can.restart_ms} ms` : t('끔')} />
                      )}
                    </>
                  )}
                  {nic.can && <TV k="IPv4" v={nic.ipv4.join(', ')} />}
                  <TV k="MAC" v={nic.mac} />
                  {nic.rx_bytes != null && (
                    <TV k="RX" v={`${num(nic.rx_packets)} packets · ${bytesTxt(nic.rx_bytes)}`} />
                  )}
                  {nic.rx_errors != null && (
                    <TV k={t('RX 오류')} v={`errors ${num(nic.rx_errors)} · dropped ${num(nic.rx_dropped)} · overruns ${num(nic.rx_fifo_errors)} · frame ${num(nic.rx_frame_errors)}`}
                      tone={rxBad ? 'amber' : undefined} />
                  )}
                  {nic.tx_bytes != null && (
                    <TV k="TX" v={`${num(nic.tx_packets)} packets · ${bytesTxt(nic.tx_bytes)}`} />
                  )}
                  {nic.tx_errors != null && (
                    <TV k={t('TX 오류')} v={`errors ${num(nic.tx_errors)} · dropped ${num(nic.tx_dropped)} · overruns ${num(nic.tx_fifo_errors)} · carrier ${num(nic.tx_carrier_errors)} · collisions ${num(nic.collisions)}`}
                      tone={txBad ? 'amber' : undefined} />
                  )}
                  {nic.flags?.length ? <TV k={t('플래그')} v={nic.flags.join(' · ')} /> : null}
                  {nic.mtu != null && <KV k="MTU" v={String(nic.mtu)} />}
                  {nic.tx_queue_len != null && <KV k="txqueuelen" v={String(nic.tx_queue_len)} />}
                  {(nic.driver || nic.bus_id) && <TV k={t('장치')} v={[nic.driver, nic.bus_id].filter(Boolean).join(' · ')} />}
                  {(nic.irq != null || nic.memory) && (
                    <TV k={t('인터럽트 · 메모리')} v={[nic.irq != null ? `IRQ ${nic.irq}` : '', nic.memory ?? ''].filter(Boolean).join(' · ')} />
                  )}
                </View>
              )}
            </View>
            );
          }) : <Text style={{ color: c.muted, fontSize: ty.body }}>—</Text>}
        </Card>
    </>
  );
  return (
    <View>
      {statusBar}
      <RpcPerf stats={rpcStats} ssd={root ? { pct: usedPct(root), hot: !!diskTemp(root)?.hot, text: [diskTemp(root)?.text, `${gb(root.avail_kb)} ${t('남음')}`].filter(Boolean).join(' · ') } : null} />
      <View style={compact ? styles.col : [ds.rowFit, styles.cards]}>{cards}</View>
    </View>
  );
}

const styles = StyleSheet.create({
  col: { flexDirection: 'column', gap: 13, paddingTop: 13 },
  procVal: { width: 90, textAlign: 'right' },
  rpcStatus: { flexDirection: 'row', flexWrap: 'wrap', alignItems: 'center', columnGap: 16, rowGap: 4, borderWidth: 1, paddingHorizontal: 13, paddingVertical: 9 },
  rpcChip: { flexDirection: 'row', alignItems: 'center', gap: 6 },
  cards: { padding: 0, paddingTop: 13 },
});

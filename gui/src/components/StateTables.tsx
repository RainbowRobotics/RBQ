import { createContext, useContext, useEffect, useState } from 'react';
import { View, Text, StyleSheet } from 'react-native';
import { useTheme } from '@/theme';
import { useDashType } from '@/lib/dashType';
import { useTelemetry } from '@/store/telemetry';
import { useFeatureArm, useFeatureCanFd, useFeatureWheel, useHasArm } from '@/store/capability';
import { armInitRejection } from '@/lib/armInit';
import { armJointDown, armPowerOff } from '@/lib/armAvailability';
import { useSimulatedRobot } from '@/lib/simulatedRobot';
import { DRIVE_RAILS, PDU_RAILS, type ConfirmReq } from '@/components/panels/PowerPanel';
import { SubHead } from '@/components/dashboard/cards';
import { FdPortPanelArt } from '@/components/panels/FdPortPanelArt';
import { V2PortPanelArt } from '@/components/panels/V2PortPanelArt';
import { PowerRowSwitch, changePower, type PowerSwitch } from '@/components/PowerRowSwitch';
import { PowerBootCell, useFdBootPower } from '@/components/PowerBootCell';
import { ConfirmModal } from '@/components/ui/ConfirmModal';
import { useRobot } from '@/store/robot';
import { useRobots, SIM_SERIAL } from '@/store/robots';
import { actions } from '@/lib/rest';
import { useNotMine } from '@/lib/spectating';
import { fdDeviceRows, setFdPorts } from '@/lib/fdDevicePower';
import { FD_PORT, FD_PORTS, type PduFdState } from '@/lib/pduFd';
import { PDU_PORT } from '@/lib/robotState';
import { pduTemps, type PduTemp } from '@/lib/pduTemps';
import type { SensorState } from '@/lib/sensorState';
import { t } from '@/lib/i18n';

const JOINT_NAMES = ['HRR0', 'HRP1', 'HRK2', 'HLR3', 'HLP4', 'HLK5', 'FRR6', 'FRP7', 'FRK8', 'FLR9', 'FLP10', 'FLK11'];
const WHEEL_NAMES = ['HRW12', 'HLW13', 'FRW14', 'FLW15'];
const ARM_NAMES = ['M0Y', 'M1P', 'M2P', 'M3Y', 'M4P', 'M5Y', 'M6E'];
const R2D = 180 / Math.PI;
const JOINT_NOTE = 'C=연결(N=미연결) · H=원점(CALIB) · R=구동(RUN)';
const CUR_LIMIT_LEG = 15;
const CUR_LIMIT_ARM = 5;
type Align = 'left' | 'right';

const Bare = createContext(false);

function Table({ title, note, widths, aligns, head, rows, tail, tail2, tailHead }: {
  title: string; note?: string; widths: number[]; aligns: Align[]; head: string[];
  rows: { cells: string[]; colors: (string | undefined)[] }[];
  tail?: (row: number) => React.ReactNode;
  tail2?: (row: number) => React.ReactNode;
  tailHead?: [string, string];
}) {
  const { c, radius } = useTheme();
  const bare = useContext(Bare);
  const ty = useDashType();
  const pad = Math.round(ty.body / 4);
  const cell = (v: string, i: number, color?: string, hdr = false) => (
    <Text key={i} numberOfLines={hdr ? 2 : 1}
      style={{
        flex: widths[i], textAlign: aligns[i], paddingVertical: pad, paddingHorizontal: 4,
        fontVariant: ['tabular-nums'], fontSize: hdr ? ty.label : ty.body, letterSpacing: hdr ? 0.4 : 0,
        fontWeight: hdr ? '700' : '500', color: hdr ? c.muted : color ?? c.text,
      }}>{v}</Text>
  );
  const tailHeadCell = (i: 0 | 1) => (
    <View style={i ? styles.tail2 : styles.tail}>{tailHead ? <Text numberOfLines={1} style={{ fontSize: ty.label, letterSpacing: 0.4, fontWeight: '700', color: c.muted }}>{tailHead[i]}</Text> : null}</View>
  );
  return (
    <View style={bare ? undefined : [styles.card, { backgroundColor: c.panel, borderColor: c.line, borderRadius: radius.md }]}>
      {bare ? null : <Text style={{ fontSize: ty.title, fontWeight: '700', letterSpacing: 0.5, color: c.muted, marginBottom: note ? 1 : 4 }}>{title}</Text>}
      {note ? <Text style={{ fontSize: ty.caption, fontWeight: '500', color: c.muted, marginBottom: 4 }}>{note}</Text> : null}
      <View style={styles.tr}>{head.map((h, i) => cell(h, i, undefined, true))}{tail ? tailHeadCell(0) : null}{tail2 ? tailHeadCell(1) : null}</View>
      {rows.map((r, ri) => (
        <View key={ri} style={[styles.tr, { borderTopWidth: 1, borderTopColor: c.line2 }]}>
          {r.cells.map((v, i) => cell(v, i, r.colors[i]))}
          {tail ? <View style={styles.tail}>{tail(ri)}</View> : null}
          {tail2 ? <View style={styles.tail2}>{tail2(ri)}</View> : null}
        </View>
      ))}
    </View>
  );
}

export type StateTableSection = 'joint' | 'imu' | 'pdu' | 'vision' | 'arm';

export function StateTables({ sections, imuFooter, bare = false, fd = null }: {
  sections?: StateTableSection[];
  imuFooter?: React.ReactNode;
  bare?: boolean;
  fd?: PduFdState | null;
}) {
  const { c } = useTheme();
  const show = (s: StateTableSection) => !sections || sections.includes(s);
  const robot = useTelemetry((s) => s.robot);
  const pdu = useTelemetry((s) => s.pdu);
  const sensors = useTelemetry((s) => s.sensors);
  const hasArm = useHasArm();
  const canFd = useFeatureCanFd();
  const simulation = useSimulatedRobot();
  const rba1 = useFeatureArm() === 'rba1';
  const ip = useRobot((s) => s.ip);
  const notMine = useNotMine();
  const sim = useRobots((s) => s.currentSerial) === SIM_SERIAL;
  const locked = notMine || sim;
  const { boot, set: setBoot } = useFdBootPower(canFd && show('pdu'));
  const [confirmReq, setConfirmReq] = useState<ConfirmReq | null>(null);
  useEffect(() => { if (notMine) setConfirmReq(null); }, [notMine]);
  const wheel = useFeatureWheel() && !hasArm;
  const GRN = c.greenTx, RED = c.redTx, ORG = c.amberTx, GRY = c.dim;

  const waitRow = [{ cells: [t('수신 대기 중…')], colors: [GRY] as (string | undefined)[] }];

  const curCell = (a: number, limit: number): [string, string | undefined] =>
    !Number.isFinite(a) ? ['-', GRY] : [a.toFixed(2), Math.abs(a) > limit ? RED : undefined];
  const torqueCell = (v: number) => (Number.isFinite(v) ? v.toFixed(1) : '-');
  const gainCell = (v: number, digits: number) => (Number.isFinite(v) ? v.toFixed(digits) : '-');

  const jointRows = (wheel ? [...JOINT_NAMES, ...WHEEL_NAMES] : JOINT_NAMES).map((nm, i) => {
    const j = robot?.joints?.[i];
    if (!j) return { cells: [nm, '-', '-', '-', '-', '-', '-', '-', '-'], colors: [undefined, GRY, GRY, GRY, GRY, GRY, GRY, GRY, GRY] };
    const status = `${j.connected ? 'C' : 'N'}·${j.calib ? 'H' : '-'}·${j.run ? 'R' : '-'}`;
    const stCol = j.run && j.calib ? GRN : j.run ? ORG : RED;
    const maxT = Math.max(j.temperature, j.statorTemp);
    const tCol = maxT >= 70 ? RED : maxT >= 60 ? ORG : undefined;
    const [cur, curCol] = curCell(j.current, CUR_LIMIT_LEG);
    return {
      cells: [nm, status, j.errors[0] ?? '-', `${j.temperature}/${j.statorTemp}`, (j.position * R2D).toFixed(1), torqueCell(j.torque), cur,
        gainCell(j.kp, 1), gainCell(j.kd, 2)],
      colors: [undefined, stCol, j.errors.length ? RED : GRY, tCol, undefined, undefined, curCol, undefined, undefined],
    };
  });

  const armJoints = hasArm ? (robot?.joints ?? []).slice(12) : [];
  const armOff = armPowerOff(pdu, simulation);
  const armRows = armJoints.map((j, i) => {
    const nm = ARM_NAMES[i] ?? `A${i}`;
    const down = i < 6 || rba1 ? armJointDown(j, armOff) : null;
    const homed = rba1 && i === 6 && j.errors.includes('PS1');
    const errors = homed ? j.errors.filter((e) => e !== 'PS1') : j.errors;
    const calib = j.calib || homed;
    const status = down === 'off' ? 'OFF' : `${j.connected ? 'C' : 'N'}·${calib ? 'H' : '-'}·${j.run ? 'R' : '-'}`;
    const rejected = i < 6 && !down ? armInitRejection(j, rba1) : null;
    const stCol = down || rejected ? RED : j.run && calib ? GRN : j.run ? ORG : RED;
    const maxT = rba1 ? j.temperature : Math.max(j.temperature, j.statorTemp);
    const tCol = maxT >= 70 ? RED : maxT >= 60 ? ORG : undefined;
    const [cur, curCol] = curCell(j.current, CUR_LIMIT_ARM);
    return {
      cells: [nm, status, rejected ?? errors[0] ?? '-', rba1 ? `${j.temperature}` : `${j.temperature}/${j.statorTemp}`,
        (j.position * R2D).toFixed(1), torqueCell(j.torque), cur],
      colors: [undefined, stCol, rejected || errors.length ? RED : GRY, tCol, undefined, undefined, curCol],
    };
  });

  const rpy = robot?.imu?.rpy ?? [0, 0, 0];
  const gyro = robot?.imu?.gyro ?? [0, 0, 0];
  const acc = robot?.imu?.acc ?? [0, 0, 0];
  const imuRows = (['Roll (x)', 'Pitch (y)', 'Yaw (z)'] as const).map((nm, i) => ({
    cells: robot?.imu ? [nm, (rpy[i] * R2D).toFixed(1), gyro[i].toFixed(2), acc[i].toFixed(2)] : [nm, '-', '-', '-'],
    colors: [undefined, ...Array(3).fill(robot?.imu ? undefined : GRY)] as (string | undefined)[],
  }));

  const b = (on?: boolean) => (on ? 'ON' : 'OFF');
  const sw = (on?: boolean) => (on ? GRN : undefined);
  const temps = pdu ? pduTemps(pdu, canFd, fd) : [];
  const tempCell = (p: PduTemp): [string, string | undefined] =>
    p.value == null ? ['-', GRY] : [p.value.toFixed(0), p.value >= p.warn ? ORG : undefined];
  type PwRow = { cells: string[]; colors: (string | undefined)[]; sw?: PowerSwitch; bootPort?: number;
    pduPort?: number };
  const pwRow = (cells: [string, string, string, string], colors: (string | undefined)[], temp?: PduTemp): PwRow => {
    if (!canFd) return { cells, colors };
    const [v, col] = temp ? tempCell(temp) : ['', undefined];
    return { cells: [...cells.slice(0, 3), v, cells[3]], colors: [...colors.slice(0, 3), col, colors[3]] };
  };
  const rail = (nm: string, r: { v: number; a: number }, on: boolean, temp?: PduTemp) =>
    pwRow([nm, r.v.toFixed(1), r.a.toFixed(1), b(on)], [undefined, on ? GRN : GRY, undefined, sw(on)], temp);
  const chgRow = (nm: string, on: boolean, reading: boolean) => (reading && pdu ? rail(nm, pdu.rails.chg, on)
    : pwRow([nm, '-', '-', b(on)], [undefined, GRY, GRY, sw(on)]));
  const drive = (nm: string, key: 'leg' | 'add' | 'ext', fdPort?: number): PowerSwitch => {
    const r = DRIVE_RAILS.find((x) => x.railKey === key)!;
    return { nm, sub: t(r.sub), on: !!pdu?.[r.bit], ask: 'always', legGuard: r.legGuard,
      fire: (next) => (canFd && fdPort != null ? actions.pduFdPort(ip, fdPort, next) : actions.pduPower(ip, r.port, next)) };
  };
  const askOf = (d?: { danger?: boolean; askOff?: boolean }): PowerSwitch['ask'] => (d?.danger ? 'always' : d?.askOff ? 'off' : 'never');
  const addNm = canFd ? 'PWR-CAN' : 'ADDON';
  const pwRows: PwRow[] = pdu ? [
    pwRow(['PDU', pdu.rails.total.v.toFixed(1), pdu.rails.total.a.toFixed(1), ''], [undefined, GRN, undefined, undefined], temps[4]),
    rail('BAT L', pdu.rails.batL, pdu.batSwL, temps[0]),
    rail('BAT R', pdu.rails.batR, pdu.batSwR, temps[1]),
    { ...rail('LEGS', pdu.rails.leg, pdu.fetLeg, temps[3]), sw: drive('LEGS', 'leg', FD_PORT.LEG_48V) },
    ...(canFd ? [] : [{ ...rail('EXTERN', pdu.rails.ext, pdu.fetExt), sw: drive('EXTERN', 'ext'), pduPort: PDU_PORT.EXT_48V }]),
    chgRow('CHG DOCK', pdu.chgS, pdu.chgS),
    chgRow('CHG PLUG', pdu.chgE, !pdu.chgS && (pdu.chgE || !canFd)),
    { ...rail(addNm, pdu.rails.add, pdu.fetAdd, temps[2]), sw: drive(addNm, 'add', FD_PORT.ARM_48V), bootPort: FD_PORT.ARM_48V, pduPort: PDU_PORT.ADD_48V },
  ] : [];
  const tempRows = (canFd ? [] : temps).map((p) => {
    const [v, col] = tempCell(p);
    return { cells: [t(p.nm), v], colors: [undefined, col] as (string | undefined)[] };
  });

  const devRows: PwRow[] = !pdu ? []
    : !canFd ? PDU_RAILS.map((r) => ({
      ...pwRow([t(r.nm), '', '', b(pdu[r.bit])], [undefined, undefined, undefined, sw(pdu[r.bit])]),
      sw: { nm: t(r.nm), sub: t(r.sub), on: pdu[r.bit], ask: askOf(r), offMsg: r.offMsg, fire: (next) => actions.pduPower(ip, r.port, next) },
      pduPort: r.port,
    }))
    : !fd ? waitRow
    : fdDeviceRows(fd).map((r) => {
      const def = FD_PORTS.find((p) => p.index === r.ports[0].index);
      const sub = r.ports.length > 1 ? PDU_RAILS.find((x) => x.nm === r.nm)?.sub : def?.sub;
      return {
        ...pwRow([t(r.nm), '', r.amps == null ? '' : r.amps.toFixed(2), r.status],
          [undefined, undefined, undefined, r.state === -1 ? RED : r.state === 'part' ? ORG : sw(r.state === 1)]),
        sw: { nm: t(r.nm), sub: sub ? t(sub) : '', on: r.on, ask: askOf(def),
          fire: (next) => setFdPorts(r.ports, next, (index, on) => actions.pduFdPort(ip, index, on)) },
        bootPort: r.ports[0].index,
      };
    });
  const powerRows = pdu ? [...pwRows, ...devRows] : waitRow;

  const mod = (has: boolean, on: boolean, fps: number): [string, string] =>
    !has ? ['N', GRY] : !on ? ['X', GRY] : [String(fps), fps === 0 ? RED : GRN];
  const absent = (s: SensorState) => !s.detected && !s.running && !s.sleep && !s.idle && !s.dead && !s.recovering;
  const vsRows = (sensors ?? []).filter((s) => s.name && (/^(BT[0-3]|FT0|RR0)$/.test(s.name) || !absent(s))).map((s) => {
    const status = s.dead ? 'DEAD' : s.recovering ? 'RECOVERING' : s.running ? 'RUN' : s.sleep ? 'SLEEP' : s.idle ? 'IDLE'
      : !s.detected ? t('미감지') : !s.powered ? t('전원 꺼짐') : !s.connected ? t('미연결') : t('대기');
    const stCol = s.dead ? RED : s.recovering ? ORG : s.running ? GRN : s.sleep ? c.accent2 : s.idle ? ORG : !s.powered ? RED : ORG;
    const [rgb, rgbC] = mod(s.rgb, s.rgbOn, s.fps[0]);
    const [ir, irC] = mod(s.ir, s.irOn, s.fps[1]);
    const [dep, depC] = mod(s.depth, s.depthOn, s.fps[2]);
    const proj = !s.projector ? 'N' : s.projectorOn ? 'ON' : 'OFF';
    return {
      cells: [s.name, status, rgb, ir, dep, proj],
      colors: [undefined, stCol, rgbC, irC, depC, !s.projector ? GRY : s.projectorOn ? ORG : GRN],
    };
  });

  return (
    <Bare.Provider value={bare}>
    <View style={styles.wrap}>
      {show('joint') && (
        <View style={{ flex: 1.12 }}>
          <Table title={t('관절 · JOINT')} note={t(JOINT_NOTE)} widths={[10, 12, 8, 12, 11, 9, 9, 13, 16]}
            aligns={['left', 'left', 'left', 'right', 'right', 'right', 'right', 'right', 'right']}
            head={['ID', 'STATUS', 'ERR', '°C B/S', 'ANGLE°', 'Nm', 'A', 'KP\n(Nm/rad)', 'KD\n(Nm·s/rad)']} rows={jointRows} />
        </View>
      )}
      {(show('imu') || show('pdu')) && (
        <View style={{ flex: 1, gap: 8 }}>
          {show('imu') && (
            <>
              <Table title="IMU" widths={[22, 20, 31, 27]} aligns={['left', 'right', 'right', 'right']}
                head={['', 'ANGLE°', 'GYRO (rad/s)', 'ACC (m/s²)']} rows={imuRows} />
              {imuFooter}
            </>
          )}
          {show('pdu') && (
            <>
              <Table title={pdu ? `${t('전원')} · ${t('배터리')} ${pdu.batPct}%` : t('전원')}
                widths={boot ? [37, 17, 13, 12, 21] : canFd ? [26, 20, 17, 15, 22] : [38, 20, 20, 22]} aligns={['left', 'right', 'right', 'right', 'right']}
                head={canFd ? ['RAIL', 'V', 'A', '°C', t('상태')] : ['RAIL', 'V', 'A', t('상태')]} rows={powerRows}
                tail={pdu ? (i) => { const s = (powerRows[i] as PwRow).sw; return s ? <PowerRowSwitch sw={s} disabled={locked} request={setConfirmReq} /> : null; } : undefined}
                tailHead={boot ? [t('전원'), t('부팅')] : undefined}
                tail2={pdu && boot ? (i) => { const r = powerRows[i] as PwRow; return r.sw && r.bootPort != null
                  ? <PowerBootCell nm={r.sw.nm} port={r.bootPort} boot={boot} set={setBoot} disabled={locked} request={setConfirmReq} /> : null; } : undefined} />
              {tempRows.length > 0 && (
                <Table title={t('온도')} widths={[70, 30]} aligns={['left', 'right']} head={[t('온도'), '°C']} rows={tempRows} />
              )}
              {bare && (
                <View>
                  <SubHead text={t('상단 포트')} />
                  {canFd ? <FdPortPanelArt compact fd={fd ?? null} disabled={locked} onPress={(p) => {
                    const s = (powerRows as PwRow[]).find((r) => r.bootPort === p.index)?.sw;
                    if (s) changePower(s, !s.on, setConfirmReq);
                  }} /> : <V2PortPanelArt compact pdu={pdu} disabled={locked} onPress={(port) => {
                    const s = (powerRows as PwRow[]).find((r) => r.pduPort === port)?.sw;
                    if (s) changePower(s, !s.on, setConfirmReq);
                  }} />}
                </View>
              )}
            </>
          )}
        </View>
      )}
      {(show('vision') || (show('arm') && armRows.length > 0)) && (
        <View style={{ flex: 1.05, gap: 8 }}>
          {show('vision') && (
            <Table title={t('비전 센서')} widths={[14, 21, 17, 16, 16, 16]} aligns={['left', 'left', 'right', 'right', 'right', 'right']}
              head={['ID', 'STATUS', 'RGB (fps)', 'IR (fps)', '3D (fps)', 'PROJ']}
              rows={vsRows.length ? vsRows : waitRow} />
          )}
          {show('arm') && armRows.length > 0 && (
            <Table title={t('팔 · ARM')} note={t(JOINT_NOTE)} widths={[14, 17, 11, 17, 15, 13, 13]} aligns={['left', 'left', 'left', 'right', 'right', 'right', 'right']}
              head={['ID', 'STATUS', 'ERR', '°C B/S', 'ANGLE°', 'Nm', 'A']} rows={armRows} />
          )}
        </View>
      )}
    </View>
    {confirmReq && (
      <ConfirmModal title={confirmReq.title} message={confirmReq.message} confirmLabel={confirmReq.confirmLabel} danger={confirmReq.danger} icon={confirmReq.icon}
        onConfirm={() => { confirmReq.run(); setConfirmReq(null); }} onClose={() => setConfirmReq(null)} />
    )}
    </Bare.Provider>
  );
}

const styles = StyleSheet.create({
  wrap: { flexDirection: 'row', gap: 8, alignItems: 'flex-start' },
  card: { borderWidth: 1, padding: 9 },
  tr: { flexDirection: 'row', alignItems: 'center' },
  tail2: { width: 62, alignItems: 'flex-end', justifyContent: 'center' },
  tail: { width: 48, alignItems: 'flex-end', justifyContent: 'center' },
});

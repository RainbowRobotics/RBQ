import { create } from 'zustand';
import { getDemoBaseRobot } from '@/lib/demoFlag';
import { authFailure, setAuthFailureHandler } from '@/lib/auth';
import { setTlsIssueHandler } from '@/lib/robotTls';
import { persist, createJSONStorage } from 'zustand/middleware';
import { fileBackedStorage } from '@/lib/fileKv';
import { useFeatures } from './capability';
import { useTelemetry } from './telemetry';
import type {
  RobotStatus, PcStatus, Trip, AggStatus, ConnectionState, GaitName, LogLine, RobotHealth,
} from '@/types/robot';

const MAX_LOGS = 2000;
const MAX_ALERTS = 200;

const _logs: LogLine[] = [];
const _alerts: LogLine[] = [];
export const getLiveLogs = (): readonly LogLine[] => _logs;
export const getLiveAlerts = (): readonly LogLine[] => _alerts;
export const alertsSince = (seq: number): LogLine[] => {
  const n = useRobot.getState().alertSeq - seq;
  return n > 0 ? _alerts.slice(-n) : [];
};

function computeAgg(r?: RobotStatus, h?: RobotHealth): AggStatus {
  if (h) return h.overall === 'fault' ? 'red' : h.overall === 'warn' ? 'amber' : 'green';
  if (!r) return 'amber';
  return r.imu && r.can_bus && r.find_pose && r.control_started ? 'green' : 'amber';
}

const noPackYet = (r: RobotStatus) => !!(r.autostart?.can_fd || useFeatures.getState().features?.can_fd)
  && useTelemetry.getState().robot?.battery.packs.every((p) => !p.connected) === true;

export type TlsPrompt = { kind: 'changed'; entryKey: string; fps: Record<number, string>; forget: number[] } | { kind: 'refuse-old'; entryKey: string };

type RobotStore = {
  conn: ConnectionState;
  route: import('@/lib/connectionRoute').Route;
  via: 'direct' | 'remote';
  relayProto: import('@/lib/connectionRoute').RelayProto;
  ip: string;
  visionIp: string;
  robot?: RobotStatus;
  health?: RobotHealth;
  lastRobotStatusAt?: number;
  pc?: PcStatus;
  trip?: Trip;
  logSeq: number;
  alertSeq: number;
  lastError: LogLine | null;
  owner: string;
  myIp: string;
  isMine: boolean;
  ownerSupport: boolean;
  agg: AggStatus;
  gait: GaitName;
  battPct: number | null;
  battV: number;

  setIp: (ip: string) => void;
  setVisionIp: (v: string) => void;
  droppedAt?: number;
  setConn: (c: ConnectionState) => void;
  setRoute: (r: import('@/lib/connectionRoute').Route, p?: import('@/lib/connectionRoute').RelayProto) => void;
  setVia: (v: 'direct' | 'remote') => void;
  connError: string | null;
  setConnError: (e: string | null) => void;
  authNeeded: boolean;
  setAuthNeeded: (v: boolean) => void;
  tlsIssue: TlsPrompt | null;
  setTlsIssue: (v: TlsPrompt | null) => void;
  authEpoch: number;
  bumpAuthEpoch: () => void;
  applyRobot: (r: RobotStatus) => void;
  applyHealth: (h: RobotHealth | undefined) => void;
  applyPc: (p: PcStatus) => void;
  applyTrip: (t: Trip) => void;
  setOwner: (owner: string) => void;
  setOwnership: (o: { owner: string; myIp: string; isMine: boolean }) => void;
  setOwnerSupport: (v: boolean) => void;
  pushLog: (l: LogLine) => void;
};

export const useRobot = create<RobotStore>()(
  persist(
    (set, get) => ({
  conn: 'disconnected',
  route: 'unknown',
  via: 'direct',
  relayProto: null,
  ip: '192.168.0.10',
  visionIp: '',
  logSeq: 0,
  alertSeq: 0,
  lastError: null,
  ownerSupport: false,
  owner: '',
  myIp: '',
  isMine: false,
  agg: 'amber',
  gait: 'STANDING',
  battPct: null,
  battV: 0,

  setIp: (ip) => set({ ip }),
  setVisionIp: (visionIp) => set({ visionIp }),
  setConn: (conn) => set((s) => ({
    conn, droppedAt: s.conn === 'connected' && conn !== 'connected' ? Date.now() : s.droppedAt,
    ...(conn === 'connected' && s.conn !== 'connected' ? { battPct: null, battV: 0 } : null),
  })),
  setRoute: (route, relayProto = null) => set({ route, relayProto }),
  setVia: (via) => set({ via }),
  connError: null,
  setConnError: (connError) => set({ connError }),
  authNeeded: false,
  setAuthNeeded: (authNeeded) => set({ authNeeded }),
  tlsIssue: null,
  setTlsIssue: (tlsIssue) => set({ tlsIssue }),
  authEpoch: 0,
  bumpAuthEpoch: () => set((s) => ({ authEpoch: s.authEpoch + 1 })),
  applyRobot: (robot) =>
    set((s) => ({
      robot,
      agg: computeAgg(robot, s.health),
      lastRobotStatusAt: Date.now(),
      gait: robot.gait_name,
      battPct: robot.battery_pct > 0 || (robot.battery_voltage > 0 && !noPackYet(robot)) ? robot.battery_pct : null,
      battV: robot.battery_voltage,
    })),
  applyHealth: (health) => set((s) => ({ health, agg: computeAgg(s.robot, health) })),
  applyPc: (pc) => set({ pc }),
  applyTrip: (trip) => set({ trip }),
  setOwner: (owner) => {
    const { myIp, owner: prevOwner, isMine: prevMine } = get();
    const isMine = !!owner && owner === myIp;
    if (owner === prevOwner && isMine === prevMine) return;
    set({ owner, isMine });
  },
  setOwnership: ({ owner, myIp, isMine }) => {
    const s = get();
    if (owner === s.owner && myIp === s.myIp && isMine === s.isMine) return;
    set({ owner, myIp, isMine });
  },
  setOwnerSupport: (ownerSupport) => { if (get().ownerSupport !== ownerSupport) set({ ownerSupport }); },
  pushLog: (l) => {
    const line: LogLine = { ...l, rxMs: l.rxMs ?? Date.now() };
    _logs.push(line);
    if (_logs.length > MAX_LOGS) _logs.splice(0, _logs.length - MAX_LOGS);
    const isAlert = line.level === 'WARNING' || line.level === 'ERROR' || line.level === 'FATAL';
    if (isAlert) {
      _alerts.push(line);
      if (_alerts.length > MAX_ALERTS) _alerts.splice(0, _alerts.length - MAX_ALERTS);
    }
    const isRed = line.level === 'ERROR' || line.level === 'FATAL';
    set((s) => ({
      logSeq: s.logSeq + 1,
      ...(isAlert ? { alertSeq: s.alertSeq + 1 } : null),
      ...(isRed ? { lastError: line } : null),
    }));
  },
    }),
    {
      name: 'rbq-robot',
      storage: createJSONStorage(() => fileBackedStorage),
      partialize: (s) => getDemoBaseRobot() ?? { ip: s.ip, visionIp: s.visionIp },
    },
  ),
);

export function askPassword(): void {
  const { conn, setConnError, setAuthNeeded } = useRobot.getState();
  if (!authFailure().probe && conn !== 'connected') setConnError('로봇 비밀번호가 맞지 않습니다 — 로봇 비밀번호를 입력하세요.');
  setAuthNeeded(true);
}
setAuthFailureHandler(askPassword);
setTlsIssueHandler((i) => {
  const { tlsIssue: cur, setTlsIssue } = useRobot.getState();
  const prev = cur?.kind === 'changed' && cur.entryKey === i.entryKey ? cur : null;
  if (i.kind === 'changed' && (prev || !cur)) {
    const fps = { ...prev?.fps, [i.port]: i.fp };
    const forget = i.forget.filter((port) => !(port in fps));
    setTlsIssue({ kind: 'changed', entryKey: i.entryKey, fps, forget });
  } else if (!cur && i.kind === 'refuse-old') setTlsIssue(i);
});

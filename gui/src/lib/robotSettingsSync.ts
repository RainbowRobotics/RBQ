import { useTelemetry } from '@/store/telemetry';
import { useVisionToggles } from '@/store/visionToggles';
import { heightAdjustNow, useFeatures } from '@/store/capability';
import { actions, VISION_PROGRAM, WEBRTC_RES } from '@/lib/rest';
import { useRobot } from '@/store/robot';
import { onStreamerCommandReady } from '@/lib/commandBus';
import { useSettings } from '@/store/settings';
import { RL_GAIT } from '@/lib/gait';

export function projectorOnFrom(sensors: { projector: boolean; projectorOn: boolean }[] | undefined): boolean | undefined {
  const withProj = sensors?.filter((x) => x.projector) ?? [];
  if (withProj.length === 0) return undefined;
  return withProj.some((x) => x.projectorOn);
}

export function resIndexFrom(r: { width?: number; height?: number } | undefined): number | undefined {
  if (!r?.width || !r?.height) return undefined;
  const i = WEBRTC_RES.findIndex((x) => x.width === r.width && x.height === r.height);
  return i >= 0 ? i : undefined;
}

let installed = false;

export function installRobotSettingsSync() {
  if (installed) return;
  installed = true;

  const syncVisionWalk = (id: number | undefined) => {
    const enabled = id === RL_GAIT.RL_WALK_VISION || id === RL_GAIT.RL_TROT_VISION_ECO ? true
      : id === RL_GAIT.RL_WALK || id === RL_GAIT.RL_TROT_ECO ? false : undefined;
    const settings = useSettings.getState();
    if (enabled !== undefined && settings.visionWalkEnabled !== enabled)
      settings.setVisionWalkEnabled(enabled);
  };
  let awaitingStatus = useRobot.getState().conn !== 'connected';
  if (!awaitingStatus) syncVisionWalk(useRobot.getState().robot?.gait_id);
  useRobot.subscribe((s, prev) => {
    if (s.conn !== 'connected' || s.ip !== prev.ip
        || prev.conn !== 'connected') {
      awaitingStatus = true;
      return;
    }
    if (s.robot === prev.robot) return;
    if (awaitingStatus || s.robot?.gait_id !== prev.robot?.gait_id) {
      awaitingStatus = false;
      syncVisionWalk(s.robot?.gait_id);
    }
  });

  useTelemetry.subscribe((s) => {
    const on = !!s.robot?.obsAvoidEnabled;
    const settings = useSettings.getState();
    if (settings.obsAvoidEnabled !== on) settings.setObsAvoidEnabled(on);
  });

  useTelemetry.subscribe((s, prev) => {
    if (s.sensors === prev.sensors) return;
    const on = projectorOnFrom(s.sensors);
    if (on === undefined) return;
    const vt = useVisionToggles.getState();
    if (Date.now() < vt.irPendingUntil) return;
    if (vt.irProjector !== on) useVisionToggles.setState({ irProjector: on });
  });

  useTelemetry.subscribe((s, prev) => {
    if (s.visionPrograms === prev.visionPrograms || !s.visionPrograms) return;
    const running = s.visionPrograms[VISION_PROGRAM.FaceDetection]?.running === true;
    const vt = useVisionToggles.getState();
    if (running && !vt.faceReported) useVisionToggles.setState({ faceReported: true });
    else if (!running && !vt.faceReported) return;
    if (vt.faceDetect === running) { if (vt.facePendingUntil) useVisionToggles.setState({ facePendingUntil: 0 }); return; }
    if (Date.now() >= vt.facePendingUntil) useVisionToggles.setState({ faceDetect: running, facePendingUntil: 0 });
  });

  let seq = 0;
  onStreamerCommandReady(() => {
    const my = ++seq;
    void (async () => {
      for (const wait of [0, 1000, 3000]) {
        if (wait) await new Promise((r) => setTimeout(r, wait));
        if (my !== seq) return;
        try {
          const ip = useRobot.getState().ip;
          const i = resIndexFrom(await actions.visionWebrtcResolutionGet(ip));
          if (i !== undefined && my === seq) useVisionToggles.setState({ resIdx: i });
          return;
        } catch { }
      }
    })();
  });

  let dockSeq = 0;
  onStreamerCommandReady(() => {
    const my = ++dockSeq;
    void (async () => {
      for (const wait of [0, 1000, 3000]) {
        if (wait) await new Promise((r) => setTimeout(r, wait));
        if (my !== dockSeq) return;
        try {
          const r = await actions.visionDockScanGet(useRobot.getState().ip);
          if (my === dockSeq) useVisionToggles.setState({ dockScanAvail: r?.available !== false });
          return;
        } catch { }
      }
      if (my === dockSeq) useVisionToggles.setState({ dockScanAvail: true });
    })();
  });

  let mapGenSeq = 0;
  onStreamerCommandReady(() => {
    const my = ++mapGenSeq;
    void (async () => {
      for (const wait of [0, 1000, 3000]) {
        if (wait) await new Promise((r) => setTimeout(r, wait));
        if (my !== mapGenSeq) return;
        try {
          const ip = useRobot.getState().ip;
          const r = await actions.visionObsMappingGet(ip);
          if (my === mapGenSeq && r?.enabled !== undefined
              && useSettings.getState().mapGenOn !== r.enabled) {
            useSettings.getState().setMapGenOn(r.enabled);
          }
          return;
        } catch { }
      }
    })();
  });

  let obsSeq = 0;
  const pushObs = () => {
    const my = ++obsSeq;
    void (async () => {
      for (const wait of [0, 1000, 3000]) {
        if (wait) await new Promise((r) => setTimeout(r, wait));
        if (my !== obsSeq || !useRobot.getState().isMine) return;
        try {
          const ip = useRobot.getState().ip;
          const s = useSettings.getState();
          await actions.visionObsMargin(ip, s.obsAvoidMargin);
          await actions.visionObsRange(ip, s.obsAvoidRange);
          await actions.visionObsStopMode(ip, s.obsAvoidMode === 'stop');
          await actions.visionObsHeightAdjust(ip, s.obsHeightAdjust && heightAdjustNow(), s.obsHeightMargin);
          return;
        } catch { }
      }
    })();
  };
  onStreamerCommandReady(pushObs);
  useFeatures.subscribe((f, p) => { if (f.features?.height_adjust === false && p.features?.height_adjust !== false) pushObs(); });
  useRobot.subscribe((r, p) => { if (r.isMine && !p.isMine) pushObs(); });
}

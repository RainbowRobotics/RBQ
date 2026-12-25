import { Fragment, useState } from 'react';
import { View, StyleSheet, type LayoutChangeEvent } from 'react-native';
import Svg, { Circle, Line, Path } from 'react-native-svg';
import { useCameraCalib } from '@/lib/cameraCalib';
import { useTelemetry } from '@/store/telemetry';
import { projectBodyPoint } from '@/lib/camProject';
import { jogIndicator, jogArrowVisible, JOG_ARROW_LEN } from '@/lib/frontFootIk';

const RADIUS_M = 0.03;
const TONE = '#FF6B47';
const FILL = 'rgba(255,107,71,0.35)';
const SHADE = 'rgba(0,0,0,0.55)';

function headingToBody([dx, dy, dz]: [number, number, number], roll: number, pitch: number): [number, number, number] {
  const cp = Math.cos(pitch), sp = Math.sin(pitch), cr = Math.cos(roll), sr = Math.sin(roll);
  const x = cp * dx - sp * dz, y = dy, z = sp * dx + cp * dz;
  return [x, cr * y + sr * z, -sr * y + cr * z];
}

export function FrontFootRefOverlay() {
  const [box, setBox] = useState({ w: 0, h: 0 });
  const cal = useCameraCalib((s) => s.front);
  const ref = useTelemetry((s) => s.frontFootRef);
  const rpy = useTelemetry((s) => s.robot?.imu.rpy);
  const onLayout = (e: LayoutChangeEvent) => setBox({ w: e.nativeEvent.layout.width, h: e.nativeEvent.layout.height });

  let shape = null;
  if (ref?.active && cal && cal.fx > 0 && cal.width > 0 && box.w > 0) {
    const p = projectBodyPoint(cal, ref.refB[0], ref.refB[1], ref.refB[2]);
    if (p) {
      const sx = box.w / cal.width, sy = box.h / cal.height;
      const r = Math.max(3, (RADIUS_M * cal.fx / p.zc) * sx);
      const cx = p.u * sx, cy = p.v * sy;
      let arrow = null;
      const d = jogIndicator.dir;
      if (d && jogArrowVisible()) {
        const [roll, pitch] = rpy ?? [0, 0, 0];
        const b = headingToBody(d, roll, pitch);
        const q = projectBodyPoint(cal, ref.refB[0] + JOG_ARROW_LEN * b[0], ref.refB[1] + JOG_ARROW_LEN * b[1], ref.refB[2] + JOG_ARROW_LEN * b[2]);
        const tx = q ? q.u * sx : cx, ty = q ? q.v * sy : cy;
        const len = Math.hypot(tx - cx, ty - cy);
        if (q && len > 1) {
          const ux = (tx - cx) / len, uy = (ty - cy) / len;
          const hl = Math.min(14, Math.max(6, len * 0.35));
          const f = (n: number) => n.toFixed(1);
          const head = `M${f(tx - hl * ux + hl * 0.5 * uy)},${f(ty - hl * uy - hl * 0.5 * ux)} L${f(tx)},${f(ty)} L${f(tx - hl * ux - hl * 0.5 * uy)},${f(ty - hl * uy + hl * 0.5 * ux)}`;
          arrow = [SHADE, TONE].map((stroke, k) => (
            <Fragment key={stroke}>
              <Line x1={cx} y1={cy} x2={tx} y2={ty} stroke={stroke} strokeWidth={k ? 2.5 : 5} strokeLinecap="round" />
              <Path d={head} fill="none" stroke={stroke} strokeWidth={k ? 2.5 : 5} strokeLinecap="round" strokeLinejoin="round" />
            </Fragment>
          ));
        }
      }
      shape = (
        <>
          <Circle cx={cx} cy={cy} r={r} fill={FILL} stroke={SHADE} strokeWidth={4} />
          <Circle cx={cx} cy={cy} r={r} fill="none" stroke={TONE} strokeWidth={2} />
          <Circle cx={cx} cy={cy} r={1.5} fill={TONE} />
          {arrow}
        </>
      );
    }
  }
  return (
    <View style={StyleSheet.absoluteFill} pointerEvents="none" onLayout={onLayout}>
      {box.w > 0 && shape && <Svg width={box.w} height={box.h}>{shape}</Svg>}
    </View>
  );
}

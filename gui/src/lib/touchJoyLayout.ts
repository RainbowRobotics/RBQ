import { JOY_SIZE } from '@/components/Joystick';

export const TOPBAR_H = 56;

export function compactJoyLayout(winW: number, winH: number) {
  const stageH = Math.max(0, winH - TOPBAR_H);
  const gutter = Math.max(0, Math.round((winW - Math.min(winW, (stageH * 16) / 9)) / 2));
  const size = Math.max(96, Math.min(128, gutter > 40 ? gutter - 16 : 128));
  const inset = gutter > 40 ? Math.max(6, Math.round((gutter - size) / 2)) : 14;
  return { gutter, size, inset };
}

export function touchJoyLayout(winW: number, winH: number, compactH: boolean) {
  if (!compactH) return { size: JOY_SIZE, inset: 24, bottom: 22 };
  const { size, inset } = compactJoyLayout(winW, winH);
  return { size, inset, bottom: 12 };
}

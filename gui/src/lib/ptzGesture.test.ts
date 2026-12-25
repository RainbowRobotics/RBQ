import { describe, expect, it } from 'vitest';
import {
  dragToStick, knobOffset, isTap, pinchSpeed, pinchStep, rulerSpeed, stepAt, panToMapDeg, fineCurve, boxRatio, boxZoomStep, STICK_R, RULER_PX,
} from './ptzGesture';

describe('ptzGesture', () => {
  it('끌기: 반지름에서 최고 속도, 화면 아래로 끌면 스틱은 아래(−)', () => {
    expect(dragToStick(STICK_R, 0)).toEqual({ x: 1, y: -0 });
    const d = dragToStick(0, STICK_R * 3);
    expect(d.x).toBeCloseTo(0); expect(d.y).toBeCloseTo(-1);
    expect(dragToStick(0, 0)).toEqual({ x: 0, y: 0 });
    const h = dragToStick(STICK_R / 2, 0);
    expect(h.x).toBeCloseTo(0.5);
    expect(fineCurve(h.x, h.y).x).toBeCloseTo(0.25);
  });

  it('노브는 반지름 안에 묶인다', () => {
    expect(knobOffset(10, 0)).toEqual({ x: 10, y: 0 });
    const k = knobOffset(STICK_R * 2, 0);
    expect(k.x).toBeCloseTo(STICK_R); expect(k.y).toBeCloseTo(0);
  });

  it('탭: 거의 안 움직이고 짧게 뗀 것만', () => {
    expect(isTap(4, 120)).toBe(true);
    expect(isTap(30, 120)).toBe(false);
    expect(isTap(2, 900)).toBe(false);
  });

  it('두 손가락: 벌리면 +, 모으면 −, 떨림은 0, 최대 4', () => {
    expect(pinchSpeed(1.05)).toBe(0);
    expect(pinchSpeed(2)).toBe(4);
    expect(pinchSpeed(0.5)).toBe(-4);
    expect(pinchSpeed(1.2)).toBe(1);
    expect(pinchSpeed(100)).toBe(4);
    expect(pinchSpeed(0)).toBe(0);
    expect(pinchSpeed(NaN)).toBe(0);
  });

  it('옛 로봇: 뗄 때 한 단계, 양끝은 그대로', () => {
    expect(pinchStep(1, 1.6)).toBe(2);
    expect(pinchStep(1, 0.6)).toBe(0);
    expect(pinchStep(1, 1.2)).toBe(1);
    expect(pinchStep(4, 3)).toBe(4);
    expect(pinchStep(0, 0.2)).toBe(0);
  });

  it('눈금자: 민 거리마다 1, 최대 4', () => {
    expect(rulerSpeed(RULER_PX - 1)).toBe(0);
    expect(rulerSpeed(RULER_PX)).toBe(1);
    expect(rulerSpeed(-RULER_PX * 2)).toBe(-2);
    expect(rulerSpeed(1e4)).toBe(4);
  });

  it('단계: 5 % 안이면 그 단계, 사이 값은 없음', () => {
    expect(stepAt(3.05)).toBe(1);
    expect(stepAt(5.4)).toBe(-1);
    expect(stepAt(null)).toBe(-1);
  });

  it('방향 지도: 팬 + 는 왼쪽 → 화면 반시계(−)', () => {
    expect(panToMapDeg(Math.PI / 2)).toBeCloseTo(-90);
    expect(panToMapDeg(null)).toBeNull();
  });

  it('상자 비율: 덜 커지는 쪽, 잘못된 크기는 1', () => {
    expect(boxRatio(1200, 600, 300, 100)).toBe(4);
    expect(boxRatio(1200, 600, 400, 300)).toBe(2);
    expect(boxRatio(1200, 600, 0, 100)).toBe(1);
  });

  it('상자 확대 단계: 목표 이하 가장 큰 단계, 지금보다 크지 않으면 없음', () => {
    expect(boxZoomStep(1, 3)).toBe(3);
    expect(boxZoomStep(1, 1200 / 400)).toBe(3);
    expect(boxZoomStep(1, 2.9)).toBeNull();
    expect(boxZoomStep(3, 4)).toBe(8);
    expect(boxZoomStep(3, 2)).toBeNull();
    expect(boxZoomStep(3.1, 2)).toBeNull();
    expect(boxZoomStep(5.4, 1.2)).toBeNull();
    expect(boxZoomStep(5.4, 1.6)).toBe(8);
    expect(boxZoomStep(16, 10)).toBe(32);
    expect(boxZoomStep(32, 3)).toBeNull();
    expect(boxZoomStep(NaN, 2)).toBeNull();
  });
});

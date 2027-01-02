import {describe,it,expect} from 'vitest';
import {footCenters,legJointsRad,rbaGripperOpen} from './robotPose';
describe('RBA gripper telemetry units',()=>{
  it('keeps small hardware angles continuous across the old .05 threshold',()=>{
    for(const angle of [.04,.05,.051,1.14])expect(rbaGripperOpen(angle,false)).toBeCloseTo(angle/1.14);
    expect(rbaGripperOpen(.051,false)).toBeGreaterThan(rbaGripperOpen(.05,false));
  });
  it('interprets only reported simulation positions as metres',()=>{
    expect(rbaGripperOpen(.04,true)).toBe(1);
    expect(rbaGripperOpen(.02,true)).toBe(.5);
    expect(rbaGripperOpen(-1,false)).toBe(0);
    expect(rbaGripperOpen(10,false)).toBe(1);
    expect(rbaGripperOpen(NaN,false)).toBe(0);
  });
});

describe('다리 미리보기 관절각 — 롤을 뒤집지 않는다',()=>{
  const footZ=(leg:number,roll:number)=>{
    const out=[0,1,2,3].map(()=>[0,0,0]);
    footCenters(legJointsRad(leg,[roll,0,0]),out);
    return out[leg][2];
  };
  it.each([0,1,2,3])('다리 %i: 롤 + 는 왼쪽, − 는 오른쪽',(leg)=>{
    expect(footZ(leg,10)).toBeLessThan(footZ(leg,0));
    expect(footZ(leg,-10)).toBeGreaterThan(footZ(leg,0));
  });
  it('그 다리 자리에만 부호 그대로 넣는다',()=>{
    const j=legJointsRad(2,[-42,180,-158.2]).map((r)=>r*180/Math.PI);
    expect(j[6]).toBeCloseTo(-42);expect(j[7]).toBeCloseTo(180);expect(j[8]).toBeCloseTo(-158.2);
    expect(j.filter((_,i)=>i<6||i>8).every((v)=>v===0)).toBe(true);
  });
});

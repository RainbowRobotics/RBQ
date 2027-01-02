import { describe, expect, it, vi } from 'vitest';

const h = vi.hoisted(() => ({ c: { redbright: 'red', green: 'green', muted: 'muted', dim: 'dim', line2: 'line2' } }));
vi.mock('react-native-svg', () => ({ Circle: 'Circle', G: 'G', Rect: 'Rect', Text: 'SvgText', default: 'Svg' }));
vi.mock('react-native', () => ({ View: 'View' }));
vi.mock('@/theme', () => ({ useTheme: () => ({ c: h.c, fonts: {} }) }));
vi.mock('@/components/anim', () => ({ Tappable: 'Tappable' }));
vi.mock('@/components/panels/PowerPanel', () => ({ DRIVE_RAILS: [], PDU_RAILS: [] }));

import { V2PortPanelArt } from './V2PortPanelArt';

type Any = any;
const emo = (pdu: Any) => {
  const { props } = V2PortPanelArt({ pdu, onPress: () => {} }) as Any;
  const k = props.conns.find((x: Any) => x.key === 'emo');
  expect(props.hit(k)).toBeNull();
  return props.look(k);
};

describe('버전 2 패널의 EMO', () => {
  it.each([[null], [{ id: 0 }], [{ id: 1 }]])('늘 회색이고 상태 글이 없다 (%o)', (pdu) => {
    expect(emo(pdu)).toEqual({ color: 'muted', sub: '' });
  });
});

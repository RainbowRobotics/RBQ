import { useCallback, useEffect, useRef, useState } from 'react';
import { Pressable, Text } from 'react-native';
import { useTheme } from '@/theme';
import { useDashType } from '@/lib/dashType';
import { notify } from '@/components/DoneToast';
import type { ConfirmReq } from '@/components/panels/PowerPanel';
import { useRobot } from '@/store/robot';
import { actions } from '@/lib/rest';
import { normalizeFdBootPower, type FdBootPower } from '@/lib/fdBootPower';
import { FD_PORT } from '@/lib/pduFd';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

export function useFdBootPower(enabled: boolean) {
  const ip = useRobot((s) => s.ip);
  const connected = useRobot((s) => s.conn === 'connected');
  const [boot, setBoot] = useState<FdBootPower | null>(null);
  const gen = useRef(0);
  useEffect(() => {
    const g = ++gen.current;
    setBoot(null);
    if (!enabled || !connected) return;
    actions.pduFdBoot(ip).then((r) => { if (g === gen.current) setBoot(normalizeFdBootPower(r)); }).catch(() => {});
  }, [ip, enabled, connected]);
  const set = useCallback(async (port: number, pullUp: boolean) => {
    const g = gen.current;
    const next = normalizeFdBootPower(await actions.pduFdBootSet(ip, port, pullUp));
    if (g === gen.current && next) setBoot(next);
  }, [ip]);
  return { boot, set };
}

export function PowerBootCell({ nm, port, boot, set, disabled, request }: {
  nm: string; port: number; boot: FdBootPower | null; set: (port: number, pullUp: boolean) => Promise<void>;
  disabled: boolean; request: (r: ConfirmReq) => void;
}) {
  const { c } = useTheme();
  const ty = useDashType();
  const on = boot?.get(port);
  if (on === undefined) return null;
  const ask = (next: boolean) => request({
    title: next ? t('부팅할 때 켤까요?') : t('부팅할 때 켜지 않을까요?'),
    message: [
      `${nm} — ${next ? t('로봇을 켤 때마다 이 전원이 저절로 켜집니다.') : t('로봇을 켜도 이 전원은 저절로 켜지지 않습니다. 필요할 때 앱에서 켜세요.')}`,
      ...(port !== FD_PORT.ARM_48V ? [] : [next ? t('전원이 켜진 채 팔이나 다른 장치를 꽂으면 보드가 상할 수 있습니다. 장치는 로봇을 끄고 달고 떼세요.')
        : t('부팅 때 팔 찾기가 켜져 있으면, 팔을 찾은 로봇은 전원을 켜 둡니다.')]),
      t('지금 전원은 그대로이고, 로봇이나 로봇 소프트웨어가 다음에 시작할 때부터 적용됩니다.'),
    ].join('\n'),
    confirmLabel: next ? t('풀업') : t('풀업 끄기'), danger: false,
    run: () => { set(port, next).catch((e) => notify(`${nm} — ${restErrorText(e)}`, 'warn')); },
  });
  return (
    <Pressable onPress={() => ask(!on)} disabled={disabled} hitSlop={{ left: 6, right: 6 }}
      accessibilityRole="button" accessibilityLabel={`${nm} · ${t('부팅')} · ${on ? t('풀업') : t('꺼짐')}`}
      style={{ width: 52, height: 20, borderRadius: 6, borderWidth: 1, borderColor: on ? c.accent2 : c.line, alignItems: 'center', justifyContent: 'center', opacity: disabled ? 0.45 : 1 }}>
      <Text numberOfLines={1} style={{ fontSize: ty.label, fontWeight: '600', color: on ? c.accent2 : c.muted }}>{on ? t('풀업') : '-'}</Text>
    </Pressable>
  );
}

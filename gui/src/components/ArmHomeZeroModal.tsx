import { useEffect, useRef, useState } from 'react';
import { View, Text, ScrollView, StyleSheet, useWindowDimensions } from 'react-native';
import { useTheme } from '@/theme';
import { Tappable } from '@/components/anim';
import { Icon } from '@/components/Icon';
import { Modal } from '@/components/ui/overlays';
import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';
import { useArmAvailable } from '@/lib/useArmAvailable';
import { useFeatureArm } from '@/store/capability';
import { arm } from '@/lib/arm';
import { t } from '@/lib/i18n';
import { restErrorText } from '@/lib/errorText';

const ARM_JOINTS = ['M0Y', 'M1P', 'M2P', 'M3Y', 'M4P', 'M5Y'];
const MODAL_MAX_W = 620;
const SEND_LOCK_MS = 10000;
const SEND_LOCK_RBA1_MS = 1500;
const r2d = (r: number) => (r * 180) / Math.PI;

export function useArmHomeZeroBlock(): string | null {
  const connected = useRobot((s) => s.conn === 'connected');
  const hasArm = useArmAvailable();
  if (!connected) return t('연결 확인 필요');
  if (!hasArm) return t('팔 전원 및 통신 확인 필요');
  return null;
}

export function ArmHomeZeroModal({ onClose }: { onClose: () => void }) {
  const { c, radius, fonts } = useTheme();
  const { width: winW, height: winH } = useWindowDimensions();
  const allJoints = useTelemetry((s) => s.robot?.joints);
  const joints = allJoints?.slice(12, 18);
  const block = useArmHomeZeroBlock();
  const rba = useFeatureArm() === 'rba1';
  const [sel, setSel] = useState<number | null>(null);
  const [sent, setSent] = useState<Record<number, boolean>>({});
  const [busy, setBusy] = useState<number | null>(null);
  const [refused, setRefused] = useState('');
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  useEffect(() => () => { if (timer.current) clearTimeout(timer.current); }, []);

  const axisBlock = rba && sel !== null && !!joints?.[sel]?.run
    ? t('이 축이 기동 중입니다 — RBA-1 은 멈춘 축에만 영점을 씁니다. 팔 전원을 껐다 켠 뒤(Auto Start 전에) 하세요.') : null;
  const canSave = !block && !axisBlock && sel !== null && busy === null;

  const save = () => {
    if (!canSave || sel === null) return;
    const j = sel;
    setRefused('');
    setBusy(j);
    const done = setTimeout(() => { setBusy(null); setSent((s) => ({ ...s, [j]: true })); }, rba ? SEND_LOCK_RBA1_MS : SEND_LOCK_MS);
    timer.current = done;
    arm.homeZeroJoint(j).catch((e) => {
      clearTimeout(done);
      setBusy((b) => (b === j ? null : b));
      setSent((s) => ({ ...s, [j]: false }));
      setRefused(`${ARM_JOINTS[j]} — ${restErrorText(e)}`);
    });
  };

  const jointBox = (i: number) => {
    const j = joints?.[i];
    const on = sel === i;
    const deg = j ? r2d(j.position) : null;
    return (
      <Tappable key={i} disabled={busy !== null} onPress={() => setSel(i)}
        accessibilityLabel={`${ARM_JOINTS[i]} J${i + 1}`}
        style={[styles.joint, {
          borderRadius: radius.sm, opacity: busy !== null && busy !== i ? 0.5 : 1,
          backgroundColor: on ? 'rgba(77,156,245,0.14)' : c.panel,
          borderColor: on ? c.accent2 : sent[i] ? 'rgba(63,185,80,0.6)' : c.line,
        }]}>
        <Text style={{ color: c.text, fontSize: 14, fontWeight: '700', width: 46 }}>{ARM_JOINTS[i]}</Text>
        <Text style={{ color: c.dim, fontSize: 11, fontFamily: fonts.mono }}>J{i + 1}</Text>
        <Text style={{ color: c.text, fontSize: 14, fontFamily: fonts.mono, marginLeft: 'auto' }}>
          {deg === null ? '—' : `${deg.toFixed(2)}°`}
        </Text>
        <Text style={{ width: 64, textAlign: 'right', fontSize: 12, fontWeight: '700',
          color: busy === i ? c.cyan : sent[i] ? c.greenTx : c.dim }}>
          {busy === i ? t('진행 중…') : sent[i] ? t('저장함') : ''}
        </Text>
      </Tappable>
    );
  };

  return (
    <Modal onClose={onClose}>
      <View style={[styles.box, {
        backgroundColor: c.panel, borderColor: c.line, borderRadius: radius.lg,
        width: Math.min(winW - 24, MODAL_MAX_W), maxHeight: winH - 24,
      }]}>
      <ScrollView contentContainerStyle={{ padding: 18 }}>
        <Text style={{ color: c.text, fontSize: 17, fontWeight: '700' }}>{t('로봇팔 관절 영점')}</Text>

        <Notice text={rba
          ? t('고른 관절의 지금 위치가 그 관절의 영점(0°)이 됩니다 — 되돌릴 수 없습니다. RBA-1 은 멈춘 축에만 씁니다 — 팔 전원을 켠 뒤 Auto Start 전에, 팔을 홈 자세(치구)에 정확히 맞추고 한 관절씩 저장하세요. 저장하면 바로 각도가 0° 근처로 바뀝니다.')
          : t('고른 관절의 지금 위치가 그 관절의 영점(0°)이 됩니다 — 되돌릴 수 없습니다. 팔을 홈 자세(치구)에 정확히 맞추고 한 관절씩 실행하세요. 저장하면 로봇이 팔 전원을 껐다 켜고 영점을 쓴 뒤 다시 껐다 켭니다(약 8초) — 그동안 팔이 힘을 잃으니 치구·받침에 올려 두세요. 끝나면 팔 제어가 꺼져 있으므로 Auto Start 를 다시 하세요.')} />
        {!!block && busy === null && <Notice text={`⛔ ${block}`} />}
        {!block && !!axisBlock && busy === null && <Notice text={`⛔ ${axisBlock}`} />}

        <View style={{ gap: 6, marginTop: 14 }}>{ARM_JOINTS.map((_, i) => jointBox(i))}</View>

        {sel !== null && sent[sel] && busy === null && (
          <Text style={{ color: c.muted, fontSize: 12, marginTop: 10 }}>
            {rba ? t('끝났습니다 — 각도가 0° 근처인지 확인하세요. 아니면 Motion 로그(home offset SET)를 확인하세요.')
              : t('끝났습니다 — 각도가 0° 근처인지 확인하세요. 아니면 Motion 로그(MANI_HOME_ZERO)를 확인하세요.')}
          </Text>
        )}
        {!!refused && <Notice text={`⛔ ${refused}`} />}

        <View style={{ flexDirection: 'row', gap: 10, marginTop: 14 }}>
          <Tappable onPress={onClose}
            style={[styles.secondary, { backgroundColor: c.elev, borderColor: c.line, borderRadius: radius.md }]}>
            <Text style={{ color: c.text, fontSize: 14, fontWeight: '600' }}>{t('닫기')}</Text>
          </Tappable>
          <Tappable disabled={!canSave} onPress={save}
            style={[styles.primary, { backgroundColor: c.red, borderRadius: radius.md, opacity: canSave ? 1 : 0.4 }]}>
            <Text style={{ color: '#fff', fontSize: 14, fontWeight: '700' }}>
              {sel === null ? t('관절을 고르세요') : `${ARM_JOINTS[sel]} ${t('영점 저장')}`}
            </Text>
          </Tappable>
        </View>
      </ScrollView>
      </View>
    </Modal>
  );
}

function Notice({ text }: { text: string }) {
  const { c, radius } = useTheme();
  return (
    <View style={[styles.notice, { borderRadius: radius.md, backgroundColor: 'rgba(210,153,34,0.10)', borderColor: 'rgba(210,153,34,0.5)' }]}>
      <View style={{ flexDirection: 'row', gap: 8, alignItems: 'flex-start' }}>
        <Icon name="warn" size={15} color={c.amber} />
        <Text style={{ color: c.amber, fontSize: 13, lineHeight: 19, flex: 1 }}>{text}</Text>
      </View>
    </View>
  );
}

const styles = StyleSheet.create({
  box: { maxWidth: '94%', borderWidth: 1, overflow: 'hidden' },
  joint: { flexDirection: 'row', alignItems: 'center', gap: 8, height: 44, paddingHorizontal: 12, borderWidth: 1 },
  notice: { borderWidth: 1, paddingHorizontal: 12, paddingVertical: 10, marginTop: 8 },
  secondary: { alignItems: 'center', justifyContent: 'center', height: 48, paddingHorizontal: 20, borderWidth: 1 },
  primary: { flex: 1, alignItems: 'center', justifyContent: 'center', height: 48, paddingHorizontal: 20 },
});

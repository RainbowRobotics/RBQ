import { useEffect, useState } from 'react';
import { Segmented } from '@/components/ui/controls';
import { useRobot } from '@/store/robot';
import { checkStaticIp, isPrivateIPv4, sameNet, suggestStaticIp, type Ipv4Setting } from '@/lib/staticIp';
import { installId } from '@/lib/installId';
import { View, Text, TextInput, StyleSheet, ScrollView, ActivityIndicator, useWindowDimensions } from 'react-native';
import { LinearGradient } from 'expo-linear-gradient';
import { useTheme } from '@/theme';
import { Icon } from '@/components/Icon';
import { Tappable } from '@/components/anim';
import { Modal } from '@/components/ui/overlays';
import { useWifi } from '@/store/wifi';
import type { WifiNetwork } from '@/lib/desktopBridge';
import { t } from '@/lib/i18n';
import { inputVFix } from '@/components/ui/controls';

export function friendlyWifiError(raw: string): string {
  if (/psk|802-11-wireless-security/i.test(raw)) return t('비밀번호가 올바르지 않습니다 (WPA 는 8자 이상)');
  if (/secret|passphrase|password|key.*(invalid|required)/i.test(raw) || /비밀|암호/.test(raw)) {
    return t('비밀번호가 올바르지 않습니다');
  }
  if (/no network with ssid|not found|없습니다/i.test(raw)) return t('네트워크를 찾을 수 없습니다');
  if (/IP configuration could not be obtained/i.test(raw)) return t('IP 를 받지 못했습니다 — DHCP 가 꺼진 망이면 IP 를 직접 넣으세요');
  if (/IP address is already in use/i.test(raw)) return t('그 IP 를 다른 기기가 쓰고 있습니다 — 끝자리를 바꾸세요');
  if (/Administrator approval was declined/i.test(raw)) return t('관리자 승인을 받지 못해 IP 를 바꾸지 못했습니다');
  if (/IP 설정 값이 올바르지 않습니다/.test(raw)) return t('IP 설정 값이 올바르지 않습니다');
  if (/timeout|timed out/i.test(raw)) return t('연결 시간이 초과되었습니다 — DHCP 가 꺼진 망이면 IP 를 직접 넣으세요');
  return raw;
}

function Bars({ strength, color, dim }: { strength: number; color: string; dim: string }) {
  const lit = Math.max(1, Math.ceil((strength / 100) * 4));
  return (
    <View style={{ flexDirection: 'row', alignItems: 'flex-end', gap: 2, height: 14 }}>
      {[5, 8, 11, 14].map((h, i) => (
        <View key={h} style={{ width: 3.5, height: h, borderRadius: 1.5, backgroundColor: i < lit ? color : dim }} />
      ))}
    </View>
  );
}

const maybeNoDhcp = (raw: string | null) => !!raw && /IP configuration could not be obtained|timeout|timed out/i.test(raw);
const onWindows = typeof navigator !== 'undefined' && /Windows/i.test(navigator.userAgent);

export function WifiPicker({ onClose }: { onClose: () => void }) {
  const { c, fonts } = useTheme();
  const { height: sh } = useWindowDimensions();
  const { networks, scanning, connecting, error, scan, connect, current } = useWifi();
  const robotIp = useRobot((s) => s.ip);
  const [sel, setSel] = useState<WifiNetwork | null>(null);
  const [pwStep, setPwStep] = useState(false);
  const [ipOpen, setIpOpen] = useState(false);
  const [ipMode, setIpMode] = useState<'auto' | 'manual'>('manual');
  const [ipAddr, setIpAddr] = useState('');
  const [ipMask, setIpMask] = useState('');
  const [ipGw, setIpGw] = useState('');
  const [pw, setPw] = useState('');
  const [showPw, setShowPw] = useState(false);
  const [hint, setHint] = useState<string | null>(null);
  const [busySsid, setBusySsid] = useState<string | null>(null);

  useEffect(() => { scan(); }, []); // eslint-disable-line react-hooks/exhaustive-deps

  const openStep = (n: WifiNetwork, needPw: boolean, withIp: boolean, keepPw = false) => {
    setSel(n); if (!keepPw) setPw(''); setPwStep(needPw); setHint(null); setIpOpen(withIp);
    if (!withIp) return;
    const mine = current?.ssid === n.ssid && current.ipMode === 'manual' && current.ip ? current.ip : null;
    const sug = suggestStaticIp(mine ?? robotIp, installId());
    setIpMode('manual'); setIpAddr(mine ?? sug.address); setIpMask(sug.mask); setIpGw(sug.gateway);
  };
  const onPick = async (n: WifiNetwork) => {
    if (connecting) return;
    if (n.secured && !n.saved) { openStep(n, true, false); return; }
    setBusySsid(n.ssid);
    const ok = await connect(n.ssid);
    setBusySsid(null);
    if (ok) { onClose(); return; }
    const err = useWifi.getState().error;
    if (maybeNoDhcp(err)) openStep(n, false, true);
    else if (n.secured) openStep(n, true, false);
  };
  const doConnect = async () => {
    if (!sel || connecting) return;
    if (pwStep && !pw) { setHint(t('비밀번호를 입력하세요')); return; }
    let ip: Ipv4Setting | undefined;
    if (ipOpen) {
      if (ipMode === 'auto') ip = { mode: 'auto' };
      else {
        const r = checkStaticIp(ipAddr, ipMask, ipGw);
        if ('error' in r) { setHint(t(r.error)); return; }
        ip = r.ok;
      }
    }
    setHint(null);
    if (await connect(sel.ssid, pwStep ? pw : undefined, ip)) { onClose(); return; }
    if (!ipOpen && maybeNoDhcp(useWifi.getState().error)) openStep(sel, onWindows && pwStep, true, true);
  };
  const ipField = (label: string, value: string, set: (v: string) => void, ph: string) => (
    <View style={{ flex: 1, minWidth: 0, gap: 4 }}>
      <Text style={{ color: c.dim, fontSize: 10.5 }}>{label}</Text>
      <TextInput value={value} onChangeText={(v) => { set(v); if (hint) setHint(null); }} onSubmitEditing={doConnect}
        autoCapitalize="none" autoCorrect={false} keyboardType="numbers-and-punctuation" placeholder={ph} placeholderTextColor={c.dim}
        style={[styles.input, { backgroundColor: c.bg, borderColor: c.line, color: c.text, fontFamily: fonts.mono, paddingHorizontal: 8 }, inputVFix]} />
    </View>
  );

  return (
    <Modal onClose={onClose}>
      <LinearGradient colors={[c.modalA, c.modalB]} style={[styles.box, { borderColor: c.line, maxHeight: Math.min(440, sh - 40) }]}>
        <View style={[styles.head, { borderBottomColor: c.line2 }]}>
          <Text style={{ fontSize: 14, fontWeight: '700', color: c.text }}>{t('네트워크 선택')}</Text>
          <View style={{ flexDirection: 'row', gap: 8 }}>
            <Tappable onPress={() => { if (!scanning) scan(); }} style={[styles.hbtn, { backgroundColor: c.elev, borderColor: c.line, opacity: scanning ? 0.6 : 1 }]}>
              {scanning ? <ActivityIndicator size="small" color={c.accent2} /> : <Icon name="wifi" size={14} color={c.muted} />}
              <Text style={{ color: c.muted, fontSize: 11 }}>{scanning ? t('검색 중…') : t('새로고침')}</Text>
            </Tappable>
            <Tappable onPress={onClose} style={[styles.hbtn, { backgroundColor: c.elev, borderColor: c.line }]}>
              <Icon name="x" size={15} color={c.muted} />
            </Tappable>
          </View>
        </View>

        {sel ? (
          <ScrollView style={{ flexShrink: 1 }} contentContainerStyle={{ padding: 18, gap: 12 }} keyboardShouldPersistTaps="handled">
            <View style={{ flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between', gap: 8 }}>
              <Text style={{ color: c.text, fontSize: 13, flexShrink: 1 }} numberOfLines={1}>
                <Text style={{ fontWeight: '700' }}>{sel.ssid}</Text>{pwStep ? ` ${t('비밀번호')}` : ''}
              </Text>
              {pwStep && (
                <Tappable onPress={() => setShowPw((v) => !v)} style={[styles.hbtn, { backgroundColor: c.elev, borderColor: c.line }]}>
                  <Text style={{ color: c.muted, fontSize: 11 }}>{showPw ? t('숨기기') : t('보기')}</Text>
                </Tappable>
              )}
            </View>
            {pwStep && <TextInput
              value={pw}
              onChangeText={(v) => { setPw(v); if (hint) setHint(null); }}
              onSubmitEditing={doConnect}
              secureTextEntry={!showPw}
              autoFocus
              autoCapitalize="none"
              placeholder={t('WiFi 비밀번호')}
              placeholderTextColor={c.dim}
              style={[styles.input, { backgroundColor: c.bg, borderColor: c.line, color: c.text, fontFamily: fonts.mono }, inputVFix]}
            />}
            {ipOpen ? (
              <View style={{ gap: 8 }}>
                <Text style={{ color: c.dim, fontSize: 11, fontWeight: '700' }}>{t('IP 설정')}</Text>
                <Segmented value={ipMode} onChange={(v) => { setIpMode(v); setHint(null); }}
                  options={[{ key: 'auto', label: t('자동(DHCP)') }, { key: 'manual', label: t('직접 입력') }]} />
                {ipMode === 'manual' && (
                  <View style={{ flexDirection: 'row', gap: 8 }}>
                    {ipField(t('IP 주소'), ipAddr, setIpAddr, '192.168.0.50')}
                    {ipField(t('서브넷 마스크'), ipMask, setIpMask, '255.255.255.0')}
                    {ipField(t('게이트웨이(선택)'), ipGw, setIpGw, '192.168.0.1')}
                  </View>
                )}
                {ipMode === 'manual' && isPrivateIPv4(robotIp) && sameNet(ipAddr, robotIp, ipMask) === false && (
                  <Text style={{ color: c.amber, fontSize: 11, lineHeight: 15 }}>
                    {t('로봇({ip})과 다른 대역입니다 — 로봇 와이파이에 붙을 거면 로봇과 같은 대역이어야 로봇에 닿습니다. 현장 망 관리자가 정해 준 값이면 그대로 두세요.').replace('{ip}', robotIp)}
                  </Text>
                )}
                <Text style={{ color: c.dim, fontSize: 10.5, lineHeight: 15 }}>
                  {ipMode === 'manual'
                    ? t('DHCP 가 꺼진 망에서 이 기기 주소를 직접 정합니다. 로봇과 같은 대역에서 다른 기기가 안 쓰는 번호로 — 현장 망이면 관리자에게 받은 값을 넣으세요.')
                    : t('망이 주는 주소를 받습니다(보통 이쪽).')}
                  {onWindows ? ` ${t('윈도우는 이 PC 의 무선 전체에 걸려 다른 와이파이에서도 그대로입니다 — 로봇을 다 쓰면 [자동(DHCP)]으로 되돌리세요. 바꿀 때 관리자 승인 창이 뜹니다.')}` : ''}
                </Text>
              </View>
            ) : (
              <Tappable onPress={() => openStep(sel, pwStep, true)}>
                <Text style={{ color: c.accent2, fontSize: 11.5 }}>{t('IP 직접 입력 ▸')}</Text>
              </Tappable>
            )}
            {hint ? <Text style={{ color: c.amber, fontSize: 11 }}>{hint}</Text> : null}
            {error ? <Text style={{ color: c.amber, fontSize: 11 }}>{friendlyWifiError(error)}</Text> : null}
            <View style={{ flexDirection: 'row', gap: 10, marginTop: 4 }}>
              <Tappable onPress={() => setSel(null)} style={[styles.abtn, { backgroundColor: c.elev, borderColor: c.line }]}>
                <Text style={{ color: c.text, fontSize: 13, fontWeight: '600' }}>{t('뒤로')}</Text>
              </Tappable>
              <Tappable onPress={doConnect} style={[styles.abtn, { backgroundColor: c.accent, borderColor: 'transparent' }]}>
                {connecting ? (
                  <>
                    <ActivityIndicator size="small" color={c.onAccent} />
                    <Text style={{ color: c.onAccent, fontSize: 13, fontWeight: '600', marginLeft: 8 }}>{t('연결 중…')}</Text>
                  </>
                ) : (
                  <Text style={{ color: c.onAccent, fontSize: 13, fontWeight: '600' }}>{t('연결')}</Text>
                )}
              </Tappable>
            </View>
          </ScrollView>
        ) : (
          <ScrollView style={{ flexShrink: 1, backgroundColor: c.modalA }} contentContainerStyle={{ padding: 12 }}>
            {error ? <Text style={{ color: c.amber, fontSize: 11, marginBottom: 12 }}>{friendlyWifiError(error)}</Text> : null}
            {scanning && networks.length === 0 ? (
              <View style={{ alignItems: 'center', paddingVertical: 24, gap: 8 }}>
                <ActivityIndicator color={c.accent2} />
                <Text style={{ color: c.dim, fontSize: 11 }}>{t('스캔 중…')}</Text>
              </View>
            ) : networks.length === 0 ? (
              <Text style={{ color: c.dim, fontSize: 12, textAlign: 'center', paddingVertical: 20 }}>{t('검색된 네트워크가 없습니다')}</Text>
            ) : (
              networks.map((n) => (
                <View key={n.ssid} style={[styles.row, { borderColor: c.line2, opacity: busySsid && busySsid !== n.ssid ? 0.45 : 1 }]}>
                <Tappable onPress={() => onPick(n)} style={styles.rowBody}>
                  {n.secured ? <Text style={{ fontSize: 12 }}>🔒</Text> : <Icon name="wifi" size={14} color={n.active ? c.green : c.muted} />}
                  <Text style={{ color: n.active ? c.green : c.text, fontSize: 13, flex: 1 }} numberOfLines={1}>
                    {n.ssid}{n.active ? t('  ·  연결됨') : ''}
                  </Text>
                  {busySsid === n.ssid ? (
                    <View style={{ flexDirection: 'row', alignItems: 'center', gap: 6 }}>
                      <ActivityIndicator size="small" color={c.accent2} />
                      <Text style={{ color: c.accent2, fontSize: 11, fontWeight: '700' }}>{t('연결 중…')}</Text>
                    </View>
                  ) : <Bars strength={n.signal} color={n.active ? c.green : c.accent2} dim={c.elev2} />}
                </Tappable>
                <Tappable onPress={() => { if (!connecting) openStep(n, n.secured && !n.saved, true); }} accessibilityLabel={`${n.ssid} ${t('IP 설정')}`}
                  style={[styles.hbtn, { backgroundColor: c.elev, borderColor: c.line, height: 26, paddingHorizontal: 8 }]}>
                  <Text style={{ color: current?.ssid === n.ssid && current.ipMode === 'manual' ? c.accent2 : c.muted, fontSize: 10.5, fontWeight: '700' }}>IP</Text>
                </Tappable>
                </View>
              ))
            )}
          </ScrollView>
        )}
      </LinearGradient>
    </Modal>
  );
}

const styles = StyleSheet.create({
  box: { width: 420, maxWidth: '100%', maxHeight: 440, borderWidth: 1, borderRadius: 18, overflow: 'hidden' },
  head: { flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between', padding: 14, borderBottomWidth: 1 },
  hbtn: { flexDirection: 'row', alignItems: 'center', gap: 6, height: 30, paddingHorizontal: 10, borderRadius: 8, borderWidth: 1 },
  row: { flexDirection: 'row', alignItems: 'center', gap: 8, paddingRight: 4, borderBottomWidth: 1 },
  rowBody: { flex: 1, minWidth: 0, flexDirection: 'row', alignItems: 'center', gap: 11, paddingVertical: 11, paddingHorizontal: 8 },
  input: { height: 40, borderRadius: 9, borderWidth: 1, paddingHorizontal: 12, fontSize: 13 },
  abtn: { flex: 1, height: 42, borderRadius: 11, borderWidth: 1, flexDirection: 'row', alignItems: 'center', justifyContent: 'center' },
});

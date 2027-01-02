import { Linking, Platform } from 'react-native';
import Constants from 'expo-constants';
import { cacheDirectory, getContentUriAsync } from 'expo-file-system/legacy';
import { downloadToFile } from '@/lib/fileDownload';
import * as IntentLauncher from 'expo-intent-launcher';
import { isDesktop } from '@/lib/desktopBridge';
import { t } from '@/lib/i18n';
import { useRobot } from '@/store/robot';
import { useTelemetry } from '@/store/telemetry';
import { CHANNEL, cmpBase, type FwChannel, type FwRelease } from '@/lib/firmwareRelease';

import { DOWNLOAD_BASE as S3_BASE, downloadHeaders } from '@/lib/downloadBase';
const APK_NAME = 'rbq-controller.apk';

const PLAY_URL = 'market://details?id=';
const ASC_APP_ID = '6792970388';

export interface AppRelease {
  tag: string;
  version: string;
  channel: FwChannel;
}

const assetBase = (rel: AppRelease): string =>
  rel.channel === 'nightly' ? `${S3_BASE}/nightly` : `${S3_BASE}/${rel.tag}`;

export const currentAppVersion = (): string => Constants.expoConfig?.version ?? '0.0.0';

export const appBuildInfo = (): { branch?: string; commit?: string; date?: string } => Constants.expoConfig?.extra?.build ?? {};

export function newerAppRelease(list: FwRelease[]): AppRelease | null {
  const top = list.find((r) => r.latest) ?? list[0];
  if (!top) return null;
  const cur = currentAppVersion();
  const isNew = top.channel === 'release'
    ? cmpBase(top.version, cur) > 0
    : top.version !== cur;
  return isNew ? { tag: top.tag, version: top.version, channel: top.channel } : null;
}

export type AppUpdateMode = 'apk' | 'appimage' | 'exe' | 'store' | 'none';

const isPlayBuild = (): boolean => Constants.expoConfig?.extra?.playBuild === true;

export async function appUpdateMode(): Promise<AppUpdateMode> {
  if (Platform.OS === 'ios') return 'store';
  if (Platform.OS === 'android') return isPlayBuild() ? 'store' : 'apk';
  if (Platform.OS === 'web' && isDesktop()) {
    try {
      const r = await fetch('/app-update?check=1', { headers: downloadHeaders });
      if (r.status !== 204) return 'none';
      return r.headers.get('x-app-mode') === 'exe' ? 'exe' : 'appimage';
    } catch {
      return 'none';
    }
  }
  return 'none';
}

async function openStore(): Promise<string> {
  const pkg = Constants.expoConfig?.android?.package ?? 'com.rainbowrobotics.rbq';
  const url = Platform.OS === 'ios'
    ? `itms-apps://apps.apple.com/app/id${ASC_APP_ID}`
    : `${PLAY_URL}${pkg}`;
  await Linking.openURL(url).catch(() =>
    Linking.openURL(
      Platform.OS === 'ios'
        ? `https://apps.apple.com/app/id${ASC_APP_ID}`
        : `https://play.google.com/store/apps/details?id=${pkg}`,
    ),
  );
  return t('스토어에서 업데이트하세요');
}

export async function runAppUpdate(
  rel: AppRelease,
  mode: AppUpdateMode,
  onProgress?: (written: number, total: number) => void,
): Promise<string> {
  if (mode === 'store') return openStore();

  if (mode === 'apk') {
    const uri = `${cacheDirectory}${APK_NAME}`;
    const url = `${assetBase(rel)}/${APK_NAME}`;
    const r = await downloadToFile(url, uri, `${url}#${rel.tag}`, onProgress).done;
    if ('status' in r && (r.status === 404 || r.status === 403)) throw new Error(t('이 릴리즈에는 앱 산출물이 없습니다 (구 릴리즈)'));
    if ('status' in r) throw new Error(`${t('다운로드 실패')} (HTTP ${r.status})`);
    const content = await getContentUriAsync(uri);
    await IntentLauncher.startActivityAsync('android.intent.action.INSTALL_PACKAGE', {
      data: content,
      flags: 1,
    });
    return t('설치 화면에서 진행하세요');
  }

  const sitting = () => {
    if (mode === 'exe' && useRobot.getState().conn === 'connected' && useTelemetry.getState().robot?.isStanding) {
      throw new Error(t('로봇이 서 있습니다 — 업데이트하면 앱이 닫혀 연결이 끊깁니다. 로봇을 앉힌 뒤 다시 누르세요'));
    }
  };
  sitting();

  const q = `channel=${encodeURIComponent(rel.channel)}&tag=${encodeURIComponent(rel.tag)}`;
  const res = await fetch(`/app-update?${q}`, { headers: downloadHeaders });
  const body = await res.text().catch(() => '');
  if (!res.ok || !/(^|\n)OK\s*$/.test(body)) {
    const err = /ERR:(.*?)\s*$/.exec(body)?.[1] ?? (body || `HTTP ${res.status}`);
    if (/40[34]/.test(err)) throw new Error(t('이 릴리즈에는 앱 산출물이 없습니다 (구 릴리즈)'));
    throw new Error(t(err));
  }
  if (mode !== 'exe') return t('교체 완료 — 앱을 재시작하면 새 버전으로 실행됩니다');
  sitting();
  const go = await fetch('/app-update?run=1', { headers: downloadHeaders });
  if (!go.ok) throw new Error(`HTTP ${go.status}`);
  return t('설치 중 — 앱이 잠시 닫혔다가 새 버전으로 다시 열립니다');
}

export async function appFetchOnly(rel: AppRelease, signal?: AbortSignal): Promise<void> {
  const q = `channel=${encodeURIComponent(rel.channel)}&tag=${encodeURIComponent(rel.tag)}&install=0`;
  const res = await fetch(`/app-update?${q}`, { signal, headers: downloadHeaders });
  const body = await res.text().catch(() => '');
  if (!res.ok || !/(^|\n)OK\s*$/.test(body)) {
    const err = /ERR:(.*?)\s*$/.exec(body)?.[1] ?? (body || `HTTP ${res.status}`);
    if (/40[34]/.test(err)) throw new Error(t('이 릴리즈에는 앱 산출물이 없습니다 (구 릴리즈)'));
    throw new Error(t(err));
  }
}

export interface AppBuild {
  name: string;
  current: boolean;
  app: boolean;
  version: string;
  tar: { name: string; size: number } | null;
  pkgs?: { name: string; size: number }[];
}

export interface AppInstallStatus {
  appimage: boolean;
  installed: boolean;
  managed: boolean;
  current: string | null;
  builds: AppBuild[];
}

export async function appInstallStatus(): Promise<AppInstallStatus | null> {
  if (Platform.OS !== 'web' || !isDesktop()) return null;
  try {
    const r = await fetch(`/app-status?channel=${encodeURIComponent(CHANNEL ?? 'release')}`, { headers: downloadHeaders });
    if (!r.ok) return null;
    return (await r.json()) as AppInstallStatus;
  } catch {
    return null;
  }
}

export async function appSelectBuild(name: string): Promise<void> {
  const r = await fetch(`/app-select?channel=${encodeURIComponent(CHANNEL ?? 'release')}&build=${encodeURIComponent(name)}`);
  const body = await r.json().catch(() => ({}));
  if (!r.ok || !body.ok) throw new Error(body.error || `HTTP ${r.status}`);
}

export async function appRemoveBuild(name: string): Promise<void> {
  const r = await fetch(`/app-remove?channel=${encodeURIComponent(CHANNEL ?? 'release')}&build=${encodeURIComponent(name)}`);
  const body = await r.json().catch(() => ({}));
  if (!r.ok || !body.ok) throw new Error(body.error || `HTTP ${r.status}`);
}

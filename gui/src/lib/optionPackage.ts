import { Platform } from 'react-native';
import { copyAsync, deleteAsync, getInfoAsync, readDirectoryAsync } from 'expo-file-system/legacy';
import { t } from '@/lib/i18n';
import type { CachedTar } from './firmwareRelease';
import { moveOldPackages, PKG_DIR } from './pkgDir';

export const OPTION_FILE_RE = /^option-([a-z]{2,16})-(v[0-9A-Za-z.+]{1,40}(-[0-9]{4})?)-(u[0-9]{2}-(x86_64|aarch64))\.rbo$/;

export interface OptionFile { name: string; label: string; system: string }

export function parseOptionFile(fileName: string): OptionFile | null {
  if (fileName.includes('..')) return null;
  const m = OPTION_FILE_RE.exec(fileName);
  return m ? { name: m[1], label: m[2], system: m[4] } : null;
}

export type OptionRow = 'installed' | 'update' | 'installable' | 'otherInstalled' | 'otherSystem';

export interface RobotOption { option: string; optionVersion: string; system: string }

export function optionRowState(file: OptionFile, robot: RobotOption): OptionRow {
  if (robot.system && file.system !== robot.system) return 'otherSystem';
  if (!robot.option) return 'installable';
  if (robot.option !== file.name) return 'otherInstalled';
  return robot.optionVersion === file.label ? 'installed' : 'update';
}

const CORE_LABEL_RE = /^core-(v[0-9A-Za-z.+]{1,40}(?:-[0-9]{4})?)-(u[0-9]{2}-(?:x86_64|aarch64))\.rbq$/;

export function optionFileFor(coreFile: string, option: string): string | null {
  const m = CORE_LABEL_RE.exec(coreFile);
  if (!m) return null;
  const name = `option-${option}-${m[1]}-${m[2]}.rbo`;
  return parseOptionFile(name) ? name : null;
}

export function optionFollow(coreFile: string, robot: Pick<RobotOption, 'option' | 'optionVersion'>): { name: string; label: string; same: boolean } | null {
  if (!robot.option) return null;
  const name = optionFileFor(coreFile, robot.option);
  const f = name ? parseOptionFile(name) : null;
  return name && f ? { name, label: f.label, same: robot.optionVersion === f.label } : null;
}

export async function optionBeside(core: { uri: string }, name: string): Promise<{ uri: string; name: string; size: number } | null> {
  if (!parseOptionFile(name)) return null;
  if (core.uri.startsWith('/fw-file?')) {
    const q = new URLSearchParams(core.uri.slice('/fw-file?'.length));
    q.set('name', name);
    const uri = `/fw-file?${q.toString()}`;
    const r = await fetch(uri, { method: 'HEAD' }).catch(() => null);
    const size = Number(r?.ok ? r.headers.get('content-length') : 0);
    return size > 0 ? { uri, name, size } : null;
  }
  if (Platform.OS === 'web' || !PKG_DIR) return null;
  const uri = `${PKG_DIR}${name}`;
  const info = await getInfoAsync(uri).catch(() => null);
  return info?.exists && info.size ? { uri, name, size: info.size } : null;
}

export const optionTitle = (name: string) => `${name.toUpperCase()} ${t('옵션')}`;

export function optionErrorText(message: string): string {
  if (/^Option package signature (missing|invalid)/.test(message)) return t('서명이 없거나 맞지 않는 옵션 파일입니다 — 레인보우로보틱스가 배포한 파일을 쓰세요');
  if (/^The robot is not sitting.*use Position Sit first$/.test(message)) return t('다리가 몸을 받치고 있어 옵션을 깔고 지울 수 없습니다 — [Position Sit] 으로 앉힌 뒤 다시 하세요');
  if (/^The robot is not sitting/.test(message)) return t('로봇이 앉아 있을 때만 옵션을 깔고 지울 수 있습니다 — 로봇을 앉힌 뒤 다시 하세요');
  if (/^The option program stopped right after starting/.test(message)) return `${t('옵션 프로그램이 켜지자마자 멈춰 깔지 않았습니다(깔려 있던 것은 그대로)')} — ${message}`;
  return message;
}

export async function sendCoreThenOption(sendCore: () => Promise<unknown>, sendOption?: () => Promise<unknown>): Promise<{ optionError?: Error }> {
  await sendCore();
  if (!sendOption) return {};
  try { await sendOption(); return {}; } catch (e) { return { optionError: e as Error }; }
}

export async function listCachedOptions(): Promise<CachedTar[]> {
  if (Platform.OS === 'web' || !PKG_DIR) return [];
  try {
    await moveOldPackages();
    const out: CachedTar[] = [];
    for (const name of (await readDirectoryAsync(PKG_DIR)).filter((n) => parseOptionFile(n))) {
      const info = await getInfoAsync(`${PKG_DIR}${name}`);
      if (info.exists && info.size) out.push({ name, size: info.size });
    }
    return out;
  } catch {
    return [];
  }
}

export async function importOptionFile(picked: { uri: string; name: string; size: number }): Promise<CachedTar | null> {
  if (Platform.OS === 'web' || !PKG_DIR) return null;
  const to = `${PKG_DIR}${picked.name}`;
  if (picked.uri !== to) {
    await deleteAsync(to, { idempotent: true });
    await copyAsync({ from: picked.uri, to });
  }
  return { name: picked.name, size: picked.size };
}

export async function removeCachedOption(name: string): Promise<void> {
  if (Platform.OS === 'web' || !PKG_DIR || !parseOptionFile(name)) return;
  await deleteAsync(`${PKG_DIR}${name}`, { idempotent: true });
  await deleteAsync(`${PKG_DIR}${name}.id`, { idempotent: true });
}

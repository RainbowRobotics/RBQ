import type { RobotAuthState } from './rest';
import { t } from './i18n';

export const MIN_PASSWORD = 8;

export const PASSWORD_CHANGE_OPEN = false;

export function shouldWarnCommonPassword(a?: RobotAuthState | null, open = PASSWORD_CHANGE_OPEN): boolean {
  return open && !!a?.secure_mode && !!a?.common_password;
}

export function validateNewPassword(next: string, confirm: string): 'mismatch' | 'too_short' | null {
  if (next !== confirm) return 'mismatch';
  if (next.length < MIN_PASSWORD) return 'too_short';
  return null;
}

export function errorCodeOf(e: unknown): string {
  if ((e as { name?: unknown } | null)?.name === 'RemoteUnsupportedError') return 'unsupported';
  const h = e as { status?: unknown; detail?: unknown } | null;
  if (!h || typeof h.status !== 'number') return 'unknown';
  if (h.status === 404 || h.status === 405) return 'unsupported';
  try {
    const code = JSON.parse(typeof h.detail === 'string' ? h.detail : '')?.error;
    return typeof code === 'string' && code ? code : 'unknown';
  } catch {
    return 'unknown';
  }
}

export function passwordErrorText(code: string): string {
  switch (code) {
    case 'wrong_current': return t('지금 로봇 비밀번호가 맞지 않습니다');
    case 'too_short': return t('새 비밀번호는 8자 이상이어야 합니다');
    case 'same_as_common': return t('모든 로봇 공통 비밀번호로는 바꿀 수 없습니다');
    case 'tls_required': return t('암호화된 연결에서만 바꿀 수 있습니다 — 다시 연결한 뒤 시도하세요');
    case 'two_pc': return t('비전 PC 가 따로 있는 로봇은 아직 비밀번호를 바꿀 수 없습니다');
    case 'throttled': return t('잠시 뒤 다시 시도하세요');
    case 'mismatch': return t('새 로봇 비밀번호 두 칸이 다릅니다');
    case 'unsupported': return t('이 로봇 소프트웨어는 비밀번호 바꾸기를 지원하지 않습니다 — 업데이트하세요');
    default: return t('로봇 비밀번호를 바꾸지 못했습니다');
  }
}

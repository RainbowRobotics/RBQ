import { describe, expect, it } from 'vitest';
import { PASSWORD_CHANGE_OPEN, errorCodeOf, passwordErrorText, shouldWarnCommonPassword, validateNewPassword } from './robotSecurity';

describe('shouldWarnCommonPassword — 보안 모드 로봇에서 공통 비번일 때만', () => {
  it('모르는 로봇(옛 소프트웨어)·일반 로봇은 경고 안 함', () => {
    expect(shouldWarnCommonPassword(undefined, true)).toBe(false);
    expect(shouldWarnCommonPassword(null, true)).toBe(false);
    expect(shouldWarnCommonPassword({ secure_mode: false, common_password: true }, true)).toBe(false);
  });
  it('보안 모드 + 공통 비번만 경고', () => {
    expect(shouldWarnCommonPassword({ secure_mode: true, common_password: true }, true)).toBe(true);
    expect(shouldWarnCommonPassword({ secure_mode: true, common_password: false }, true)).toBe(false);
  });
  it('비번 바꾸기를 열기 전(기본)엔 보안 모드 + 공통 비번이어도 경고 안 함 — 바꿀 칸이 없으니 떠밀지 않는다', () => {
    expect(PASSWORD_CHANGE_OPEN).toBe(false);
    expect(shouldWarnCommonPassword({ secure_mode: true, common_password: true })).toBe(false);
  });
});

describe('validateNewPassword — 보내기 전에 앱이 거르는 것', () => {
  it('두 칸이 다르면', () => expect(validateNewPassword('abcdefgh', 'abcdefgx')).toBe('mismatch'));
  it('8자 미만이면', () => expect(validateNewPassword('abc', 'abc')).toBe('too_short'));
  it('빈 값이면', () => expect(validateNewPassword('', '')).toBe('too_short'));
  it('통과', () => expect(validateNewPassword('abcdefgh', 'abcdefgh')).toBeNull());
});

const HttpError = class extends Error { constructor(public status: number, m: string, public detail = '') { super(m); } };

describe('errorCodeOf — 로봇이 준 거절 코드', () => {
  it('본문의 error 를 읽는다', () => {
    expect(errorCodeOf(new HttpError(403, 'x', '{"status":"error","error":"wrong_current"}'))).toBe('wrong_current');
    expect(errorCodeOf(new HttpError(409, 'x', '{"error":"two_pc"}'))).toBe('two_pc');
  });
  it('옛 로봇(404·405)은 unsupported', () => {
    expect(errorCodeOf(new HttpError(404, 'x', '{"error":"not found"}'))).toBe('unsupported');
    expect(errorCodeOf(new HttpError(405, 'x'))).toBe('unsupported');
  });
  it('원격 연결로 터널이 없는 옛 로봇(RemoteUnsupportedError)은 unsupported — 그 로봇엔 바꾸기 라우트도 없다', () => {
    const e = Object.assign(new Error('/api/auth/password — 원격 연결에서는 사용할 수 없습니다'), { name: 'RemoteUnsupportedError' });
    expect(errorCodeOf(e)).toBe('unsupported');
  });
  it('본문이 JSON 이 아니거나 다른 오류면 unknown', () => {
    expect(errorCodeOf(new HttpError(500, 'x', '<html>'))).toBe('unknown');
    expect(errorCodeOf(new Error('boom'))).toBe('unknown');
  });
});

describe('passwordErrorText — 코드마다 다른 문구', () => {
  const codes = ['wrong_current', 'too_short', 'same_as_common', 'tls_required', 'two_pc', 'throttled', 'mismatch', 'unsupported'];
  it('알려진 코드는 서로 다른 한국어 문구', () => {
    const texts = codes.map(passwordErrorText);
    expect(new Set(texts).size).toBe(codes.length);
    for (const s of texts) expect(s).toMatch(/[가-힣]/);
  });
  it('모르는 코드는 일반 문구', () => {
    expect(passwordErrorText('weird')).toBe(passwordErrorText('unknown'));
    expect(codes.map(passwordErrorText)).not.toContain(passwordErrorText('unknown'));
  });
});

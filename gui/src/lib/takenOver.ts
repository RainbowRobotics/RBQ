export function takenOverBy(raw: string): string | null {
  if (!raw.startsWith('{"t":"superseded"')) return null;
  try {
    const m = JSON.parse(raw);
    return m?.t === 'superseded' ? String(m.by ?? '') : null;
  } catch {
    return null;
  }
}

export const TAKEN_OVER_TEXT = '다른 기기({by})가 이 로봇에 연결해 제어권을 가져갔습니다 — [다시 연결]을 누르면 되찾습니다.';

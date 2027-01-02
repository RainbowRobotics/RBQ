import { t } from '@/lib/i18n';
import { getLang } from '@/store/lang';

const JOINTS_HOLD = '다리가 몸을 받치고 있습니다 — [Position Sit] 으로 앉힌 뒤 다시 하세요';
const LEGS_HELD = '외부 프로그램(SDK·RLWalk)이 다리를 움직이고 있습니다';
const NO_LOC = '위치 추정이 꺼져 있습니다 — 먼저 켜세요';
const NO_MAP = '불러온 지도가 없습니다 — 먼저 지도를 불러오세요';
const DISK = '저장하지 못했습니다 — 로봇 저장 공간을 확인하세요';
const NOT_READY = '로봇 프로그램이 아직 준비되지 않았습니다 — 잠시 뒤 다시 하세요';
const UNSUPPORTED = '이 로봇의 소프트웨어에는 이 기능이 없습니다 — 로봇을 업데이트하세요.';

const REASON_KO: Record<string, string> = {
  'not owner': '제어권이 없습니다 — 상단바에서 제어권을 가져오세요',
  'robot is moving, stop first': '로봇이 움직이고 있습니다 — 멈춘 뒤 다시 하세요',
  'robot is standing, sit down first': '로봇이 서 있습니다 — 앉힌 뒤 다시 하세요',
  'robot is not sitting': '로봇이 앉아 있지 않습니다 — 앉힌 뒤 다시 하세요',
  'the legs hold the body up, use Position Sit first': JOINTS_HOLD,
  'PC reboot is blocked: the legs hold the body up, use Position Sit first': JOINTS_HOLD,
  'an SDK program is controlling the legs': LEGS_HELD,
  'an external program (SDK or RLWalk) controls the legs': LEGS_HELD,
  'body QC is running': '바디 QC 가 돌고 있습니다',
  'rbq.service is not running': '로봇 서비스가 돌고 있지 않습니다',
  'the option program is not running': '옵션 프로그램이 돌고 있지 않습니다',
  'not a CAN FD robot': 'CAN FD 로봇에서만 할 수 있습니다',
  'this power board cannot turn off its LEDs or buzzer': '이 로봇의 전원 보드는 LED·부저를 끌 수 없습니다',
  'heightmap is not running': '계단 맵이 돌고 있지 않습니다',
  'Heightmap did not answer; check running state and software version': '계단 맵이 응답하지 않습니다 — 켜져 있는지, 로봇 소프트웨어가 최신인지 확인하세요',
  'Stop walking and wait for the robot to be still before changing stair tuning': '걷기를 멈추고 로봇이 가만히 선 뒤 다시 하세요',
  'heightmap request pending': '앞의 계단 맵 요청을 처리하고 있습니다 — 잠시 뒤 다시 하세요',
  'shared memory not ready': NOT_READY,
  'vision ipc not ready': NOT_READY,
  'network not ready': NOT_READY,
  'audio not ready': NOT_READY,
  'no microphone': '로봇에 마이크가 없습니다',
  'unknown command route': UNSUPPORTED,
  'stop driving first': '로봇이 주행 중입니다 — 주행을 멈춘 뒤 다시 하세요',
  'map not loaded': NO_MAP,
  'map not loaded or localization not running': '지도를 불러오고 위치 추정을 켠 뒤 다시 하세요',
  'localization is not running': NO_LOC,
  'localization not running': NO_LOC,
  'localization is running, stop it first': '위치 추정이 켜져 있습니다 — 끈 뒤 다시 하세요',
  'no path to the goal from here': '여기서 목표까지 이어진 길이 없습니다',
  'already at the goal': '이미 목표에 있습니다',
  'node not found': '그 지점을 지도에서 찾지 못했습니다',
  'nothing to resume': '이어서 할 주행이 없습니다',
  'task is already running': '작업이 이미 돌고 있습니다',
  'task is running': '작업이 돌고 있습니다 — 멈춘 뒤 다시 하세요',
  'task list is empty': '작업 목록이 비어 있습니다',
  'no task file in the map folder': '이 지도에 저장된 작업이 없습니다',
  'the robot is on a stair': '로봇이 계단에 있습니다 — 평지로 옮긴 뒤 다시 하세요',
  'no way back to the base from here (no BASE node, no link, or beside a stair)': '여기서 기지까지 이어진 길이 없습니다 — BASE 지점과 이어진 길을 확인하세요',
  'the robot is down (E-STOP or fall) - stand it up first': '로봇이 비상정지했거나 넘어져 있습니다 — 먼저 일으키세요',
  'no marker of this map in view': '이 지도의 마커가 카메라에 보이지 않습니다',
  'no picture from the marker camera': '마커를 볼 카메라 영상이 오지 않습니다',
  'map has no points': '지도에 점이 없습니다',
  'slam running': '지도를 만드는 중입니다 — 멈춘 뒤 다시 하세요',
  'localization is not good after the mode change': '주행 모드로 바꾼 뒤 위치를 다시 잡지 못했습니다 — 위치 추정을 확인하세요',
  'no cloud0.csv to restore from': '되돌릴 원본 지도가 없습니다',
  'annotation not saved (disk full?)': DISK,
  'map not saved (disk full?)': DISK,
  'schedule not saved (disk full?)': DISK,
};

const PATH = /^\/\S+ (?:→|—) /;
const REFUSED = /^(?:command status |HTTP |status )?(\d{3})(?: \(([\s\S]*)\))?$/;

function bodyError(e: { body?: unknown; detail?: unknown }): string | undefined {
  let body = e.body as { error?: unknown } | undefined;
  if (!body && typeof e.detail === 'string') try { body = JSON.parse(e.detail); } catch { }
  return typeof body?.error === 'string' && body.error ? body.error : undefined;
}

export function restErrorText(e: unknown): string {
  const err = (e && typeof e === 'object' ? e : {}) as { name?: string; message?: string; body?: unknown; detail?: unknown };
  if (err.name === 'RemoteUnsupportedError') return t('이 로봇 소프트웨어는 원격에서 이 기능을 지원하지 않습니다 — 로봇을 업데이트하거나 같은 네트워크에서 연결하세요');
  const text = (err.message ?? String(e)).replace(PATH, '');
  if (/^(?:\S+ )?(?:command )?응답 없음/.test(text)) return t('로봇이 응답하지 않습니다');
  if (/연결 전\(command 채널 미등록\)$/.test(text)) return t('연결이 없어 보내지 않았습니다');
  const refused = text.match(REFUSED);
  const why = bodyError(err) ?? (refused ? refused[2] : text);
  if (refused && !why) return `${t('로봇이 처리하지 못했습니다')} (HTTP ${refused[1]})`;
  return getLang() === 'en' ? t(why) : REASON_KO[why] ?? why;
}

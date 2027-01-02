#!/usr/bin/env python3
"""D430 QC 결과를 운영보드로 올린다 — QC PC 에서 돈다. 닫힌 생산 로트만, 로트 단위로.

  python3 d430_push.py login --email <회사 메일>                 # 슬랙 DM 으로 로그인 코드가 온다
  python3 d430_push.py login --email <회사 메일> --code <코드>   # 세션 저장(30일)
  python3 d430_push.py status                                     # 세션 남은 날 · 로트와 올림 여부
  python3 d430_push.py push <로트 이름>                           # 그 로트의 실행 기록(+ 메모)을 올린다
  python3 d430_push.py memo <로트 이름> --text <글>               # 닫힌 로트 메모 — 올릴 때 운영보드 그 카메라들 메모 칸에
  python3 d430_push.py status --json                              # 앱(Streamer)용

세션은 현장 담당자 본인 것(~/.d430-qc/ops-session, 600). 다시 올려도 안전하다 — 보드가 같은 기록은 duplicate 로 돌려준다.
운영보드 주소: --board > env D430_BOARD > ops.rbq.rainbow-robotics.com(12-08 회사 도메인으로 — 그 전 판으로 로그인한 세션은 한 번 다시 로그인).
python3 표준 라이브러리만 쓴다.
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

BOARD = "https://ops.rbq.rainbow-robotics.com"
DATA = Path.home() / "d430_data"
SESSION = Path.home() / ".d430-qc" / "ops-session"
COOKIE = "rb_session"
TTL_DAYS = 30   # 보드 세션 30일 고정(쓰는 동안 늘지 않는다)
UA = "d430-push/1"


class Fail(Exception):
    pass


def d430_mac(serial):
    """운영보드 열쇠 — RealSense 시리얼로 셈한 MAC(02: + FNV-1a 64 의 아래 5바이트). 운영보드 qc.d430_mac 과 같은 셈."""
    h = 0xCBF29CE484222325
    for b in serial.encode():
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return "02:" + ":".join(f"{(h >> s) & 0xFF:02x}" for s in (32, 24, 16, 8, 0))


def call(board, method, path, body=None, cookie=None):
    """(상태, JSON, Set-Cookie 들)"""
    req = urllib.request.Request(board.rstrip("/") + path, method=method, data=None if body is None else json.dumps(body).encode())
    req.add_header("User-Agent", UA)
    req.add_header("Accept", "application/json")
    if body is not None:
        req.add_header("Content-Type", "application/json")
    if cookie:
        req.add_header("Cookie", f"{COOKIE}={cookie}")
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            return r.status, json.loads(r.read() or b"{}"), r.headers.get_all("Set-Cookie") or []
    except urllib.error.HTTPError as e:
        raw = e.read()
        try:
            j = json.loads(raw)
        except ValueError:
            j = {"detail": raw.decode(errors="replace")[:200]}
        return e.code, j, []
    except (urllib.error.URLError, TimeoutError, OSError) as e:
        raise Fail(f"운영보드에 닿지 않습니다({board}): {getattr(e, 'reason', e)} — 인터넷 연결을 확인하세요")


def detail(j):
    d = j.get("detail") if isinstance(j, dict) else None
    return d if isinstance(d, str) else json.dumps(j, ensure_ascii=False)[:200]


def load_session(board):
    try:
        s = json.loads(SESSION.read_text())
    except (OSError, ValueError):
        raise Fail("로그인하지 않았습니다 — python3 d430_push.py login --email <회사 메일>")
    if s.get("board") != board:
        raise Fail(f"저장된 세션은 {s.get('board')} 것입니다 — {board} 에 다시 로그인하세요")
    if s.get("expires_at", 0) <= time.time():
        raise Fail("세션이 만료됐습니다(30일) — python3 d430_push.py login 으로 다시 로그인하세요")
    return s


def save_session(s):
    SESSION.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    tmp = SESSION.with_suffix(".tmp")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(s, f)
    os.replace(tmp, SESSION)


def cmd_login(a):
    if not a.code:
        st, j, _ = call(a.board, "POST", "/api/auth/start", {"email": a.email})
        if st != 200:
            raise Fail(f"코드 요청 실패({st}): {detail(j)}")
        print(f"{a.email} 의 슬랙 DM 으로 코드를 보냈습니다. 받은 코드로: python3 d430_push.py login --email {a.email} --code <코드>")
        return
    st, j, cookies = call(a.board, "POST", "/api/auth/verify", {"email": a.email, "code": a.code})
    if st != 200:
        raise Fail(f"로그인 실패({st}): {detail(j)}")
    token = next((c.split(";", 1)[0].split("=", 1)[1] for c in cookies if c.startswith(COOKIE + "=")), "")
    if not token:
        raise Fail("로그인은 됐지만 세션 쿠키가 오지 않았습니다")
    save_session({"board": a.board, "cookie": token, "email": a.email, "name": j.get("name", ""), "saved_at": int(time.time()), "expires_at": int(time.time()) + TTL_DAYS * 86400})
    print(f"로그인됨: {j.get('name', a.email)} — {TTL_DAYS}일 뒤 만료")


def lots(data):
    out = []
    for lf in sorted((data / "lots").glob("*/lot.json")):
        try:
            out.append((lf.parent, json.loads(lf.read_text())))
        except ValueError:
            print(f"  ! {lf} 를 읽지 못함", file=sys.stderr)
    return out


def units(lot):
    """센서 대수 — runs 파일 이름 NNNN_<시리얼>.json 의 서로 다른 시리얼"""
    return len({f[5:-5] for f in lot.get("runs", []) if isinstance(f, str) and len(f) > 10})


def uploaded(d):
    try:
        return json.loads((d / "upload.json").read_text())
    except (OSError, ValueError):
        return None


def lot_state(d, lot):
    """(상태, 이유) — open · test · blocked · ready · uploaded. 메모가 올린 뒤 바뀌었으면 ready"""
    name = lot.get("name", d.name)
    if lot.get("closed_at") is None:
        return "open", "열려 있음 — 로트를 닫은 뒤 올립니다"
    if lot.get("mode") != "production" or name.startswith("T-"):
        return "test", "시험 로트 — 올리지 않습니다"
    try:
        check_lot(d, lot)
    except Fail as e:
        return "blocked", str(e)
    u = uploaded(d)
    if u and u.get("complete") and u.get("memo", "") == lot.get("memo", ""):
        return "uploaded", ""
    return "ready", "메모가 바뀜 — 다시 올립니다" if u and u.get("complete") else ""


def reachable(board):
    """운영보드가 답하나(상태 코드는 상관없다) — 로그인 전에도 인터넷을 보이려고"""
    try:
        urllib.request.urlopen(urllib.request.Request(board, method="HEAD", headers={"User-Agent": UA}), timeout=5).close()
        return True
    except urllib.error.HTTPError:
        return True
    except (urllib.error.URLError, TimeoutError, OSError):
        return False


def nm(args):
    try:
        return subprocess.run(["nmcli"] + args, capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return ""


def wifi_ssid():
    """동글이 붙은 와이파이 이름 — 로봇 쪽 AP(모드 ap)는 뺀다. 없으면 빈 값"""
    for line in nm(["-t", "-f", "TYPE,STATE,CONNECTION", "dev"]).splitlines():
        f = [x.replace("\\:", ":") for x in re.split(r"(?<!\\):", line)] + ["", "", ""]
        if f[0] != "wifi" or not f[1].startswith("connected") or not f[2]:
            continue
        if nm(["-g", "802-11-wireless.mode", "con", "show", f[2]]).strip() == "ap":
            continue
        return nm(["-g", "802-11-wireless.ssid", "con", "show", f[2]]).strip().replace("\\:", ":") or f[2]
    return ""


def status_json(a):
    sess = None
    online = None   # 세션 확인에서 알게 되면 그 값
    try:
        s = load_session(a.board)
        sess = {"name": s.get("name") or s.get("email"), "email": s.get("email"), "days": int((s["expires_at"] - time.time()) // 86400), "ok": True, "error": ""}
        try:
            st, _, _ = call(a.board, "GET", "/api/auth/me", cookie=s["cookie"])
            online = True
            if st == 401:
                sess.update(ok=False, error="운영보드가 세션을 거절했습니다 — 다시 로그인하세요")
        except Fail as e:
            online = False
            sess["error"] = str(e)   # 인터넷이 없으면 저장된 세션만 보인다(ok 그대로)
    except Fail as e:
        sess = {"name": "", "email": "", "days": 0, "ok": False, "error": str(e)}
    if online is None:
        online = reachable(a.board)
    net = {"online": online, "ssid": wifi_ssid() if online else ""}
    out = []
    for d, lot in sorted(lots(a.data), key=lambda x: x[1].get("opened_at") or "", reverse=True):
        st, why = lot_state(d, lot)
        u = uploaded(d) or {}
        out.append({"name": lot.get("name", d.name), "mode": lot.get("mode", ""), "count": len(lot.get("runs", [])), "units": units(lot), "opened_at": lot.get("opened_at"),
                    "closed_at": lot.get("closed_at"), "memo": lot.get("memo", ""), "state": st, "reason": why, "uploaded_at": u.get("at") if u.get("complete") else None})
    print(json.dumps({"board": a.board, "session": sess, "net": net, "lots": out}, ensure_ascii=False))


def cmd_status(a):
    if a.json:
        return status_json(a)
    try:
        s = load_session(a.board)
        st, j, _ = call(a.board, "GET", "/api/auth/me", cookie=s["cookie"])
        days = (s["expires_at"] - time.time()) / 86400
        print(f"세션: {j.get('name', s['email'])} · {days:.0f}일 남음" if st == 200 else f"세션: 보드가 거절({st}) — 다시 로그인하세요")
    except Fail as e:
        print(f"세션: {e}")
    print(f"데이터: {a.data}")
    for d, lot in lots(a.data):
        u = uploaded(d)
        try:
            check_lot(d, lot)
            state = "올림 " + u["at"] if u and u.get("complete") else "올릴 것"
        except Fail as e:
            state = f"못 올림 — {e}"
        print(f"  {lot.get('name')}  {len(lot.get('runs', []))}건  {state}")


def check_lot(d, lot):
    """올릴 수 있는 로트인지 — 아니면 Fail"""
    name = lot.get("name", d.name)
    if lot.get("closed_at") is None:
        raise Fail(f"{name} 은 아직 열려 있습니다 — 앱에서 로트를 닫은 뒤 올리세요")
    if lot.get("mode") != "production" or name.startswith("T-"):
        raise Fail(f"{name} 은 시험 로트라 올리지 않습니다")
    files = [d / "runs" / f for f in lot.get("runs", [])]
    missing = [f.name for f in files if not f.exists()]
    if missing:
        raise Fail(f"{name}: 실행 기록 파일이 없습니다 {missing}")
    runs = [(f, json.loads(f.read_text())) for f in files]
    running = [f.name for f, j in runs if j.get("end") == "running"]
    if running:
        raise Fail(f"{name}: 끝나지 않은 기록 {running} — HAL 을 다시 켜면 interrupted 로 마감됩니다")
    return runs


def cmd_memo(a):
    d = a.data / "lots" / a.lot
    p = d / "lot.json"
    try:
        lot = json.loads(p.read_text())
    except (OSError, ValueError):
        raise Fail(f"로트 {a.lot} 가 없습니다({d})")
    if lot.get("closed_at") is None:
        raise Fail(f"{a.lot} 은 아직 열려 있습니다 — 메모는 닫은 로트에 남깁니다")
    text = a.text.strip()[:1000]
    if text:
        lot["memo"] = text
    else:
        lot.pop("memo", None)
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(lot, ensure_ascii=False, indent=2))
    os.replace(tmp, p)
    print(f"{a.lot}: 메모 {'남김' if text else '지움'}")


def cmd_push(a):
    d = a.data / "lots" / a.lot
    try:
        lot = json.loads((d / "lot.json").read_text())
    except (OSError, ValueError):
        raise Fail(f"로트 {a.lot} 가 없습니다({d})")
    runs = check_lot(d, lot)
    s = load_session(a.board)
    results, ok = [], True
    for f, j in runs:
        serial = str(j.get("serial", ""))
        raw = {**j, "upload": {"product": "d430", "serial": serial, "mac": d430_mac(serial)}}   # 운영보드가 열쇠·시리얼을 이 블록으로 확인
        body = {"kind": "d430", "mac": d430_mac(serial), "raw": raw, "at": j.get("started_at"), "sw_version": (j.get("software") or {}).get("rbq", ""),
                "station": str(j.get("station", "")), "source_file": f"{a.lot}/runs/{f.name}"}
        st, r, _ = call(a.board, "POST", "/api/qc/runs", body, cookie=s["cookie"])
        if st == 401:
            raise Fail("보드가 세션을 거절했습니다 — python3 d430_push.py login 으로 다시 로그인하세요")
        if st != 201:
            ok = False
            results.append({"file": f.name, "error": f"{st} {detail(r)}"})
            print(f"  {f.name}  실패 {st}: {detail(r)}")
            continue
        results.append({"file": f.name, "id": r.get("id"), "result": r.get("result"), "duplicate": r.get("duplicate", False)})
        print(f"  {f.name}  → #{r.get('id')} {r.get('result')}{' (이미 있음)' if r.get('duplicate') else ''}")
    memo = lot.get("memo", "")
    if memo and ok:   # 로트 메모 → 그 로트 카메라들 메모 칸(시각 = 로트 닫은 때 — 다시 올려도 한 줄)
        for serial in dict.fromkeys(str(j.get("serial", "")) for _, j in runs):
            st, r, _ = call(a.board, "POST", f"/api/qc/units/{d430_mac(serial)}/notes", {"text": f"[{a.lot}] {memo}", "at": lot["closed_at"]}, cookie=s["cookie"])
            if st != 201:
                ok = False
                print(f"  메모 {serial}  실패 {st}: {detail(r)}")
    rec = {"board": a.board, "at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"), "by": s.get("name") or s.get("email"), "complete": ok, "memo": memo, "runs": results}
    (d / "upload.json").write_text(json.dumps(rec, ensure_ascii=False, indent=2))
    print(f"{a.lot}: {len(results)}건 중 {sum('id' in r for r in results)}건 올림" + ("" if ok else " — 실패한 건은 다시 push 하세요"))
    if not ok:
        raise Fail("일부 실패")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default=os.environ.get("D430_BOARD", BOARD))
    ap.add_argument("--data", type=Path, default=Path(os.environ.get("D430_DATA", DATA)))
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("login")
    p.add_argument("--email", required=True)
    p.add_argument("--code")
    p = sub.add_parser("status")
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("push")
    p.add_argument("lot")
    p = sub.add_parser("memo")
    p.add_argument("lot")
    p.add_argument("--text", required=True)
    a = ap.parse_args(argv)
    a.data = a.data.expanduser()
    try:
        {"login": cmd_login, "status": cmd_status, "push": cmd_push, "memo": cmd_memo}[a.cmd](a)
    except Fail as e:
        print(f"[d430_push] {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

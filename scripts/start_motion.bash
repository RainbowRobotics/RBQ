#!/bin/bash

APP_NAME="Motion"
APP_PATH="bin-$(uname -m)"
# The nightly ships bin-x86_64/ and bin-aarch64/ side by side; pick this machine's.
# build.bash (host, devcontainer, or via docker/run.bash) always writes bin-<arch>/
# directly - fail loudly rather than falling through to a confusing "binary not found".
if [ ! -d "$APP_PATH" ]; then
    echo "ERROR: $APP_PATH not found - this build carries no binaries for $(uname -m)." >&2
    exit 1
fi
CMD_ARGS=()

echo -ne "\033]0;$APP_NAME\007"

print_help() {
    echo "Usage: bash scripts/start_motion.bash [OPTIONS]"
    echo "Options:"
    echo "  --help                    Display this help message and exit."
    echo "  --sim                     Run in simulator mode."
    echo "  --rb1                     RB1 Arm enabled. DEFAULT false"
    echo "  --rba-1                   RBA-1 Arm enabled. DEFAULT false"
    echo "  --lims_ex                 LIMS_EX enabled. DEFAULT false"
    echo "  --wheel                   RBQ WHEEL enabled. DEFAULT false"
    echo "  --platform <name>         Robot platform profile (rbq10 ...). --sim only. DEFAULT rbq10"
    echo "  --rbh                     Humanoid (RBH): create its shared memory, Network serves port 8000. DEFAULT false"
    echo "  --payload <name>          Attach a sim payload (ptz). --sim only."
    echo "  --qc body                 Body QC (r-pc, CAN, lan2can) before assembly - no motion apps; run it from the app (Maintenance > Body QC)."
    echo "  -i, --interface <name>    CycloneDDS network interface (forwarded to Network). DEFAULT lo"
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --help) print_help; exit 0 ;;
        --sim) CMD_ARGS+=("--sim"); shift ;;
        --rb1) CMD_ARGS+=("--arm" "rb1"); shift ;;
        --rba-1|--rba1) CMD_ARGS+=("--arm" "rba1"); shift ;;
        --lims_ex) CMD_ARGS+=("--arm" "lims_ex"); shift ;;
        --wheel) CMD_ARGS+=("--wheel"); shift ;;
        --platform) CMD_ARGS+=("--platform" "$2"); shift 2 ;;
        --rbh) CMD_ARGS+=("--rbh"); shift ;;
        --qc) CMD_ARGS+=("--qc" "$2"); shift 2 ;;
        --payload) CMD_ARGS+=("--payload" "$2"); shift 2 ;;
        -i|--interface) CMD_ARGS+=("--interface" "$2"); shift 2 ;;
        *) echo "Unknown argument: $1"; print_help; exit 1 ;;
    esac
done

# A cloned SSD keeps the previous board's port name in RBQ.bash, and CycloneDDS aborts Network and Vision on a name
# that does not exist: use the port holding the robot address instead (body QC 'Robot interface' fixes RBQ.bash).
# When no port has it (profiles bound to the old board's ports), Motion rebinds them and picks the port itself (NetHeal.h).
for i in "${!CMD_ARGS[@]}"; do
    [ "${CMD_ARGS[$i]}" = "--interface" ] || continue
    IF="${CMD_ARGS[$((i + 1))]}"
    [ -z "$IF" ] || [ "$IF" = "lo" ] || [ -e "/sys/class/net/$IF" ] && continue
    ROBOT_IF=""
    for _ in $(seq 1 15); do   # at boot the address may still be coming up
        ROBOT_IF=$(ip -4 -o addr show 2>/dev/null | awk '$4 ~ /^192\.168\.0\.10\// {print $2; exit}')
        [ -n "$ROBOT_IF" ] && break
        sleep 1
    done
    if [ -n "$ROBOT_IF" ]; then
        echo "Interface $IF does not exist - using $ROBOT_IF (port with 192.168.0.10)"
        CMD_ARGS[$((i + 1))]="$ROBOT_IF"
    fi
done

# Body QC mode switched on from the app (POST /api/qc/body/mode, rcl/RestApi.h kBodyQcModeFile)
if [ -f "$HOME/.config/RBQ/body_qc_mode" ] && [[ " ${CMD_ARGS[*]} " != *" --qc "* ]] && [[ " ${CMD_ARGS[*]} " != *" --sim "* ]]; then
    echo "Body QC mode (switched on from the app) - starting Motion --qc body"
    CMD_ARGS+=("--qc" "body")
fi

# 이 PC(같은 PID 이름공간)의 $1 만 찾는다 — 개발 PC 에선 도커 시뮬(CI 러너·scn-here)의 Motion·Mujoco 도 같은 이름으로 보여
# "이미 실행 중"으로 막혔다(11-23). NSpid 칸 수가 나와 같으면 같은 이름공간. 못 읽으면 내 것으로 친다(예전 동작). rcl/ProcessManager.h 와 같다
own_pids() {
    local me p n
    me=$(awk '/^NSpid:/{print NF}' /proc/$$/status 2>/dev/null)
    for p in $(pgrep -x "$1"); do
        [ -r "/proc/$p/status" ] || continue
        n=$(awk '/^NSpid:/{print NF}' "/proc/$p/status" 2>/dev/null)
        { [ -z "$me" ] || [ -z "$n" ] || [ "$n" = "$me" ]; } && echo "$p"
    done
}

if [ -n "$(own_pids "$APP_NAME")" ]; then
    echo "$APP_NAME is already running. Please close it before starting a new instance."
    sleep 10
    exit 1
fi

if [ ! -f "$APP_PATH/$APP_NAME" ]; then
    echo "$APP_NAME application not found."
    echo "Compile it first."
    sleep 10
    exit 1
fi

# Everything this window prints - FILE_LOG, crash backtraces, the output of the apps it starts - also goes to
# log/console/<start time>-<app>.log: it was on screen only and went with the window (robot 11-04 11:08).
# `script` gives the app a terminal of its own, so the window shows what it did before. At each (re)start files
# older than 30 days go, then the oldest idle ones while the folder is over 1 GB.
# ponytail: one run's file has no size cap - add rotation if an app ever floods its console for hours.
CONSOLE_DIR="$PWD/log/console"
mkdir -p "$CONSOLE_DIR"
CONSOLE_LOG="$CONSOLE_DIR/$(date +%Y-%m-%d_%H%M%S)-$APP_NAME.log"
run_logged() {
    find "$CONSOLE_DIR" -name '*.log' -mtime +30 -delete 2>/dev/null
    while [ "$(du -sm "$CONSOLE_DIR" | cut -f1)" -gt 1024 ]; do
        old=$(find "$CONSOLE_DIR" -name '*.log' -mmin +10 -printf '%T@ %p\n' | sort -n | head -1 | cut -d' ' -f2-)
        [ -n "$old" ] || break
        rm -f "$old"
    done
    echo "=== $(date '+%F %T') start: $*" >> "$CONSOLE_LOG"
    # In the background, so a closed window still ends the app: `script` outlives its terminal's hangup, so the window's
    # SIGHUP no longer reached the app and the next start found it running (#1312). Ending `script` ends the app - its
    # terminal hangs up. `<&0` keeps the window's input (a background job would get /dev/null).
    SHELL=/bin/bash script -qfea -c "$(printf '%q ' "$@")" "$CONSOLE_LOG" <&0 &
    RUN_PID=$!
    trap 'echo "=== $(date "+%F %T") window closed (SIGHUP) - ending it" >> "$CONSOLE_LOG"; kill -TERM "$RUN_PID" 2>/dev/null; wait "$RUN_PID"; exit 129' HUP
    wait "$RUN_PID"
    # How it ended, to the journal and the console log: a crash without a handler left nothing (Tori 11-03~09, apport only)
    local rc=$? sig=
    [ "$rc" -gt 128 ] && sig=" (signal $((rc - 128)) SIG$(kill -l $((rc - 128)) 2>/dev/null))"
    echo "=== $(date '+%F %T') exit $rc$sig: $*" | tee -a "$CONSOLE_LOG"
    return "$rc"
}

while true; do
    pid=$(own_pids "$APP_NAME")
    if [ -z "$pid" ]; then
        (cd "$APP_PATH" && run_logged sudo ./"$APP_NAME" "${CMD_ARGS[@]}")
    fi
    sleep 2
done

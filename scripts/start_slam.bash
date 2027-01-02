#!/bin/bash

APP_NAME="SLAMNAV_3D"
APP_PATH="bin-$(uname -m)"
# The nightly ships bin-x86_64/ and bin-aarch64/ side by side; pick this machine's.
# build.bash (host, devcontainer, or via docker/run.bash) always writes bin-<arch>/
# directly - fail loudly rather than falling through to a confusing "binary not found".
if [ ! -d "$APP_PATH" ]; then
    echo "ERROR: $APP_PATH not found - this build carries no binaries for $(uname -m)." >&2
    exit 1
fi
CMD_ARGS=("--start")   # 손으로 띄운 실행 = 사용자 시작 — 앱의 시작 요청을 기다리지 않는다

echo -ne "\033]0;$APP_NAME\007"

print_help() {
    echo "Usage: bash scripts/start_sim.bash [OPTIONS]"
    echo "Options:"
    echo "  --help                    Display this help message and exit."
    echo "  --sim                     Run in simulator mode (skips the HAL LiDAR gate)."
    echo "  -i, --interface <name>    Ignored — SLAMNAV_3D uses Zenoh, not CycloneDDS (kept for sim.bash)."
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --help) print_help; exit 0 ;;
        --sim) CMD_ARGS+=("--sim"); shift ;;
        -i|--interface) shift 2 ;;
        *) echo "Unknown argument: $1"; print_help; exit 1 ;;
    esac
done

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

cd $APP_PATH

while true; do
    pid=$(own_pids "$APP_NAME")
    if [ -z "$pid" ]; then
        ./"$APP_NAME" "${CMD_ARGS[@]}"
    fi
    sleep 2
done

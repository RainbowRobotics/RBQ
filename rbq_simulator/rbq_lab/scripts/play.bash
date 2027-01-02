#!/bin/bash

print_help() {
    echo "Usage: $0 [options]"
    echo ""
    echo "Options:"
    echo "  --task TASK_NAME    set task name"
    echo "  --num_envs NUM      set number of environments"
    echo "  --headless          set headless mode"
    echo "  --sim_device DEV    set simulation device (e.g. cuda:0, cpu)"
    echo "  --help              show this help"
    echo ""
    echo "Every option goes to play.py. Full list: bash scripts/python.bash rbq_lab/play.py --help"
}

CMD_ARGS=(--task=rbq10_play)   # a --task given after it wins

while [[ $# -gt 0 ]]; do
    case $1 in
        --help) print_help; exit 0 ;;
        --sim_device|--sim_device=*) CMD_ARGS+=("${1/--sim_device/--device}"); shift ;;   # play.py calls it --device
        *) CMD_ARGS+=("$1"); shift ;;
    esac
done

SCRIPTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GYM_DIR="$(dirname "$SCRIPTS_DIR")"
PACKAGE_NAME=$(grep "name=" "$GYM_DIR/setup.py" | awk -F"['\"]" '{print $2}')
bash "$SCRIPTS_DIR/python.bash" rbq_lab/play.py "${CMD_ARGS[@]}"

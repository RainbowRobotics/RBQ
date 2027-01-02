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
    echo "Every option goes to play.py. Full list: bash scripts/python.bash rbq_gym/play.py --help"
}

CMD_ARGS=(--task rbq10)   # a --task given after it wins

while [[ $# -gt 0 ]]; do
    case $1 in
        --help) print_help; exit 0 ;;
        *) CMD_ARGS+=("$1"); shift ;;
    esac
done

SCRIPTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GYM_DIR="$(dirname "$SCRIPTS_DIR")"
PACKAGE_NAME=$(grep "name=" "$GYM_DIR/setup.py" | awk -F"['\"]" '{print $2}')
bash "$SCRIPTS_DIR/python.bash" "$GYM_DIR/$PACKAGE_NAME/play.py" "${CMD_ARGS[@]}"

gui_git_info() {
    case "${RBQ_VERSION:-}" in *-ci) return 0 ;; esac
    RBQ_GIT_BRANCH="${RBQ_GIT_BRANCH:-$(git -C "$1" rev-parse --abbrev-ref HEAD 2>/dev/null || true)}"
    RBQ_GIT_COMMIT="${RBQ_GIT_COMMIT:-$(git -C "$1" log -1 --abbrev=8 --format='%h %cs' 2>/dev/null || true)}"
    export RBQ_GIT_BRANCH RBQ_GIT_COMMIT
}

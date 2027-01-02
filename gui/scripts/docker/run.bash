#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
RES_DIR=""
if [ -d "$PROJECT_DIR/../resources" ]; then
    RES_DIR="$(cd "$PROJECT_DIR/../resources" && pwd)"
else
    echo "[gui-docker] ⚠resources/ 없음 — 시뮬 자산 생성(npm run mujoco:sync)이 실패해 빌드가 멈춥니다." >&2
fi
DOCS_DIR=""
[ -d "$PROJECT_DIR/../docs/ko/manual/gui" ] && DOCS_DIR="$(cd "$PROJECT_DIR/../docs" && pwd)"

RAW_BRANCH_NAME=$(git -C "$PROJECT_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "unknown")
SANITIZED_BRANCH_NAME=$(echo "$RAW_BRANCH_NAME" | sed 's#[/_]#-#g' | tr '[:upper:]' '[:lower:]')
IMAGE_NAME="rbq-gui-${SANITIZED_BRANCH_NAME}"
CACHE_DIR="${RBQ_GUI_CACHE_DIR:-$PROJECT_DIR/.docker}"

if docker info &>/dev/null; then DOCKER="docker"; else DOCKER="sudo docker"; fi
if [ -f "$PROJECT_DIR/../scripts/docker/prune.bash" ]; then
    source "$PROJECT_DIR/../scripts/docker/prune.bash"
else
    owned_run() { $DOCKER run "$@"; }
fi

NO_CACHE_ARG=()
BUILD_ARGS=()
DO_SETUP=false
DO_BUILD=false
DO_CHECK=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --setup) DO_SETUP=true; shift ;;
        --build) DO_BUILD=true; shift ;;
        --check) DO_CHECK=true; shift ;;
        --no-cache) NO_CACHE_ARG=(--no-cache); shift ;;
        --web|--apk|--linux|--desktop|--all) BUILD_ARGS+=("$1"); shift ;;
        --help) cat <<'USAGE'
Usage: bash scripts/docker/run.bash [stage] [targets...] [--no-cache]
  stage (default: --setup then --build)
    --setup   build the Docker image only
    --build   build inside the container (runs --setup first if the image is missing)
    --check   npm ci + tsc --noEmit + vitest run inside the container
  targets: --web --apk --linux --desktop --all (default: everything for Linux)
  output:  $CONTROLLER_BIN_DIR (default gui/build-out/)
USAGE
            exit 0 ;;
        *) echo "Unknown argument: $1"; exit 1 ;;
    esac
done
if ! $DO_SETUP && ! $DO_BUILD && ! $DO_CHECK; then DO_SETUP=true; DO_BUILD=true; fi

PLATFORM_ARG=(--platform linux/amd64)

if { $DO_BUILD || $DO_CHECK; } && ! $DO_SETUP && ! $DOCKER image inspect "$IMAGE_NAME" &>/dev/null; then
    echo "[gui-docker] 이미지($IMAGE_NAME) 없음 — --setup 자동 선행"
    DO_SETUP=true
fi

if $DO_SETUP; then
    echo "[gui-docker] 이미지 빌드: $IMAGE_NAME"
    $DOCKER build "${NO_CACHE_ARG[@]}" "${PLATFORM_ARG[@]}" --file "$SCRIPT_DIR/Dockerfile" --network host -t "$IMAGE_NAME" "$PROJECT_DIR"
fi

run_in_image() {
    mkdir -p "$CACHE_DIR/home"
    [ -n "${CONTROLLER_BIN_DIR:-}" ] && mkdir -p "$CONTROLLER_BIN_DIR"
    local init_d="$CACHE_DIR/gradle/init.d"
    rm -f "$init_d/rbq-maven-mirror.gradle"
    if [ -z "${RBQ_MAVEN_MIRROR+x}" ] && [ "${GITHUB_ACTIONS:-}" != true ] && [ "$(uname -s)" = Linux ] &&
        [ -f "$PROJECT_DIR/../scripts/docker/compile-cache.bash" ]; then
        source "$PROJECT_DIR/../scripts/docker/compile-cache.bash"
        RBQ_MAVEN_MIRROR=$(inhouse_url 8585)
    fi
    if [ -n "${RBQ_MAVEN_MIRROR:-}" ] && ! curl -sf --max-time 3 "${RBQ_MAVEN_MIRROR%/}/health" >/dev/null; then
        echo "[gui-docker] ⚠Maven 캐시 무응답(${RBQ_MAVEN_MIRROR%/}) — 이번 빌드는 외부 저장소로 직접 받는다(느릴 수 있다)" >&2
    elif [ -n "${RBQ_MAVEN_MIRROR:-}" ]; then
        mkdir -p "$init_d"
        sed "s#@MIRROR@#${RBQ_MAVEN_MIRROR%/}#g" "$SCRIPT_DIR/maven-mirror.gradle" > "$init_d/rbq-maven-mirror.gradle"
        echo "[gui-docker] Maven 캐시: ${RBQ_MAVEN_MIRROR%/}"
    fi
    owned_run --rm \
        "${PLATFORM_ARG[@]}" \
        --user "$(id -u):$(id -g)" \
        --network host \
        -e RBQ_VERSION \
        -e RBQ_CHANNEL \
        -e RBQ_APP_NAME \
        -e RBQ_APP_ICON \
        -e RBQ_APP_ROBOT \
        -e RBQ_GIT_BRANCH \
        -e RBQ_GIT_COMMIT \
        -e RBQ_APK_ABIS \
        "${CACHE_ARGS[@]}" \
        -e GRADLE_OPTS="-Dorg.gradle.jvmargs=-Xmx8g" \
        -v "$PROJECT_DIR":/workspace/gui \
        -v "$CACHE_DIR":/workspace/cache \
        ${RES_DIR:+-v "$RES_DIR":/workspace/resources:ro} \
        ${DOCS_DIR:+-v "$DOCS_DIR":/workspace/docs:ro} \
        ${CONTROLLER_BIN_DIR:+-e CONTROLLER_BIN_DIR=/workspace/bin-out} \
        ${CONTROLLER_BIN_DIR:+-v "$CONTROLLER_BIN_DIR":/workspace/bin-out} \
        "$IMAGE_NAME" bash -c "cd /workspace/gui && $1"
}
CACHE_ARGS=()
compile_cache() {
    local init_d="$CACHE_DIR/gradle/init.d" push=false
    rm -f "$init_d/rbq-shared-cache.gradle"
    [ -f "$PROJECT_DIR/../scripts/docker/compile-cache.bash" ] || return 0
    source "$PROJECT_DIR/../scripts/docker/compile-cache.bash"
    compile_cache_pick
    [ -n "$COMPILE_CACHE_MODE" ] || return 0
    [ "$COMPILE_CACHE_MODE" = pr ] && push=true
    mkdir -p "$init_d"
    sed -e "s#@URL@#$COMPILE_CACHE_URL#" -e "s#@PUSH@#$push#" "$SCRIPT_DIR/shared-cache.gradle" > "$init_d/rbq-shared-cache.gradle"
    compile_cache_ccache "$CACHE_DIR/ccache-launch" /workspace/cache/ccache-launch
    CACHE_ARGS=("${CCACHE_ARGS[@]}" -e CCACHE_COMPILERCHECK=content -e CCACHE_INODECACHE=true
                -e "RBQ_METRO_CACHE_URL=$COMPILE_CACHE_URL/metro")
    CACHE_ARGS+=(-e ORG_GRADLE_PROJECT_reactNativeDevServerIp=localhost)
    [ "$push" = true ] && CACHE_ARGS+=(-e RBQ_METRO_CACHE_PUSH=1)
    BUILD_CMD=$(compile_cache_wrap "$BUILD_CMD")
}
if $DO_CHECK; then
    echo "[gui-docker] check: deps + tsc + eslint + vitest + proxy TLS + electron"
    run_in_image "bash build.bash --deps && npx tsc --noEmit && npm run lint && npx vitest run && npm run test:proxy && cd electron && npm ci --omit=dev --no-audit --no-fund && node --test"
    echo "✅ gui check 통과"
fi
if $DO_BUILD; then
    RBQ_VERSION="${RBQ_VERSION:-$(git -C "$PROJECT_DIR" describe --tags --dirty --always 2>/dev/null || true)}"
    export RBQ_VERSION
    source "$PROJECT_DIR/scripts/git-info.bash"
    gui_git_info "$PROJECT_DIR"

    echo "[gui-docker] 컨테이너 빌드: build.bash ${BUILD_ARGS[*]:-(무인자 — 컨테이너 OS 자동)}"
    BUILD_CMD="bash build.bash ${BUILD_ARGS[*]:-}"
    compile_cache
    run_in_image "$BUILD_CMD"

    echo "✅ gui 도커 빌드 완료 — 산출물: ${CONTROLLER_BIN_DIR:-$PROJECT_DIR/build-out}/"
elif ! $DO_CHECK; then
    echo "✅ gui 도커 이미지 준비 완료: $IMAGE_NAME (빌드는 --build)"
fi

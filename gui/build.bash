#!/usr/bin/env bash

set -euo pipefail

APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${CONTROLLER_BIN_DIR:-$APP_DIR/build-out}"
HOST_OS="$(uname -s)"

sha256_16() { { command -v sha256sum >/dev/null && sha256sum "$1" || shasum -a 256 "$1"; } | cut -c1-16; }
java_major() { java -version 2>&1 | head -1 | sed -E 's/.*version "([0-9]+).*/\1/' | grep -E '^[0-9]+$' || echo 0; }

BUILD_WEB=false
BUILD_APK=false
BUILD_DESKTOP=false
BUILD_IOS=false
DEPS_ONLY=false
CLEAN_NATIVE=false

if [ $# -eq 0 ]; then
    BUILD_WEB=true
    case "$HOST_OS" in
        Linux)  BUILD_APK=true; BUILD_DESKTOP=true ;;
        Darwin) BUILD_APK=true ;;
        MINGW*|MSYS*|CYGWIN*) BUILD_APK=true; BUILD_DESKTOP=true ;;
        *) echo "[WARN] 미확인 OS($HOST_OS) — web만 빌드" ;;
    esac
fi
while [[ $# -gt 0 ]]; do
    case "$1" in
        --web)     BUILD_WEB=true;     shift ;;
        --apk)     BUILD_APK=true;     shift ;;
        --linux|--desktop) BUILD_DESKTOP=true; shift ;;
        --ios)     BUILD_IOS=true;     shift ;;
        --all)     BUILD_WEB=true; BUILD_APK=true; BUILD_DESKTOP=true; shift ;;
        --clean-native) CLEAN_NATIVE=true; shift ;;
        --deps)    DEPS_ONLY=true; shift ;;
        *) echo "[ERROR] Unknown argument: $1"; exit 1 ;;
    esac
done

need() {
    command -v "$1" >/dev/null 2>&1 || {
        echo "[ERROR] '$1' 없음 — 레포 루트에서 'bash gui/setup.bash' 실행 필요 ($2)"
        exit 1
    }
}

need node "웹/APK/데스크탑 공통"
cd "$APP_DIR"

LOCK_DIR="$APP_DIR/.build.lock"
if ! mkdir "$LOCK_DIR" 2>/dev/null; then
    echo "[ERROR] 다른 빌드가 진행 중 ($LOCK_DIR 존재) — 끝나길 기다리거나, 죽은 빌드면 'rmdir $LOCK_DIR' 후 재시도"
    exit 1
fi
trap 'rmdir "$LOCK_DIR" 2>/dev/null' EXIT

STAMP_FILE="node_modules/.rbq-stamp"
WANT_STAMP="node$(node -v | cut -d. -f1)-lock$(sha256_16 package-lock.json)"
if [ "$(cat "$STAMP_FILE" 2>/dev/null)" != "$WANT_STAMP" ]; then
    echo "[INFO] 의존성 설치 (npm ci) — 최초이거나 lock/node 버전 변경"
    npm ci --no-audit --no-fund
    echo "$WANT_STAMP" > "$STAMP_FILE"
fi
$DEPS_ONLY && exit 0

APP_VERSION="${RBQ_VERSION:-$(git -C "$APP_DIR" describe --tags --dirty --always 2>/dev/null || true)}"
APP_VERSION="${APP_VERSION#v}"
[[ "$APP_VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+ ]] || APP_VERSION="0.0.0-dev"
export RBQ_VERSION="$APP_VERSION"
echo "[INFO] 버전: $APP_VERSION"

VER_STAMP="$APP_DIR/.expo/rbq-version-stamp"
source "$APP_DIR/scripts/git-info.bash"
gui_git_info "$APP_DIR"
STAMP_NOW="$APP_VERSION ${RBQ_GIT_BRANCH:-} ${RBQ_GIT_COMMIT:-} $(date -u +%F)"
case "$APP_VERSION" in *-ci) STAMP_NOW="$APP_VERSION" ;; esac
if [ "$(cat "$VER_STAMP" 2>/dev/null)" != "$STAMP_NOW" ]; then
    echo "[INFO] 버전·빌드 정보 변경 감지 — metro 캐시 무효화 (${TMPDIR:-/tmp}/metro-cache)"
    rm -rf "${TMPDIR:-/tmp}/metro-cache"
    mkdir -p "$APP_DIR/.expo" && echo "$STAMP_NOW" > "$VER_STAMP"
fi
mkdir -p "$OUT_DIR"

PREBUILD_STAMP="$APP_DIR cfg:$(cat app.json app.config.js 2>/dev/null | { command -v sha256sum >/dev/null && sha256sum || shasum -a 256; } | cut -c1-16) ch:${RBQ_NIGHTLY:-0}/${RBQ_PLAY:-0}/${RBQ_CHANNEL:-none}"

sync_version_name() {
    local f="$1"
    [ -f "$f" ] || return 0
    grep -q "versionName \"${APP_VERSION}\"" "$f" && return 0
    sed -i.bak -E "s/(versionName )\"[^\"]*\"/\1\"${APP_VERSION}\"/" "$f" && rm -f "$f.bak"
    echo "[INFO] versionName → ${APP_VERSION} (prebuild 재생성 없이 제자리 갱신)"
}

if $CLEAN_NATIVE; then
    echo "[INFO] 네이티브 캐시 정리 (.cxx + node_modules 내 android/build + gradle clean)..."
    [ -d node_modules ] && find node_modules -maxdepth 3 -type d -name .cxx -path '*/android/*' -exec rm -rf {} + 2>/dev/null || true
    [ -d node_modules ] && find node_modules -maxdepth 3 -type d -name build -path '*/android/*' -exec rm -rf {} + 2>/dev/null || true
    rm -rf android/app/.cxx android/.cxx
    [ -d android ] && (cd android && ./gradlew clean --console=plain)
    echo "✅ 네이티브 캐시 정리 완료"
fi

node tools/i18n-check.js || { echo "[ERROR] i18n 누락 — 위 목록을 채우고 다시 빌드할 것"; exit 1; }
envval() { local v="${!1:-}"; [ -n "$v" ] || v=$(grep -hs "^$1=" .env.local .env | head -1 | cut -d= -f2-); printf %s "$v"; }

for V in EXPO_PUBLIC_SUPABASE_URL EXPO_PUBLIC_SUPABASE_ANON_KEY; do
    if [ -z "${!V:-}" ] && ! grep -qs "^$V=." .env .env.local; then
        echo "⚠️  $V 없음(env·.env·.env.local 모두) — 원격 로그인·로그 업로드 없는 빌드가 된다"
    fi
done

if $BUILD_WEB; then
    echo "[INFO] 웹 빌드 (expo export)..."
    npm run mujoco:sync
    npx expo export --platform web
    rm -rf "$OUT_DIR/web"
    cp -r dist "$OUT_DIR/web"

    PROXY_BIN="$OUT_DIR/rbq-proxy"
    npx pkg tools/rbq-web-proxy.js --targets host --output "$PROXY_BIN" || PROXY_BIN=""
    if [ -n "$PROXY_BIN" ]; then
        cat > "$OUT_DIR/run-web.sh" <<'RUNWEB'
#!/usr/bin/env bash
# RBQ Controller web: ./run-web.sh [robot IP] [vision IP]
# Default 127.0.0.1 = local simulator. Open http://<this PC>:8090 (served to the LAN).
# Uses port 8090 like the desktop app — run one at a time.
cd "$(dirname "$0")"
# The packaged proxy resolves relative paths inside its own snapshot, so --dist must be absolute
RUNWEB
        printf ': "${RBQ_DOWNLOAD_BASE:=%s}" "${RBQ_REVIEW:=%s}"\nexport RBQ_DOWNLOAD_BASE RBQ_REVIEW\n' \
            "$(envval EXPO_PUBLIC_DOWNLOAD_BASE)" "$(envval EXPO_PUBLIC_REVIEW_URL)" >> "$OUT_DIR/run-web.sh"
        cat >> "$OUT_DIR/run-web.sh" <<'RUNWEB'
exec ./rbq-proxy --robot "${1:-127.0.0.1}" ${2:+--robot-vision "$2"} --port 8090 --dist "$(pwd)/web" --host 0.0.0.0
RUNWEB
        chmod +x "$OUT_DIR/run-web.sh"
    else
        echo "[WARN] 프록시 실행파일 생성 실패(pkg) — 웹 실행은 'node tools/rbq-web-proxy.js' 사용"
    fi

    cat > "$OUT_DIR/README.txt" <<'ARTREADME'
RBQ Controller build output

- rbq-controller-<version>.apk     Android package
- rbq-controller-<arch>.AppImage   Linux executable (no install: chmod +x, then run)
- rbq-controller-x64-setup.exe     Windows installer (built on Windows only)
- web/ + run-web.sh + rbq-proxy    Web version: ./run-web.sh [robot IP]  ->  browser http://<this PC>:8090
                                   (no IP = local simulator; Node not required)

Note: the desktop app and run-web.sh both use port 8090 — run one at a time.
run-web.sh serves the whole LAN (phones/tablets on the same network can open it).
ARTREADME
    echo "✅ 웹: $OUT_DIR/web/ (+run-web.sh, README.txt)"
fi

if $BUILD_APK; then
    need java "APK 빌드"
    JAVA_MAJOR="$(java_major)"
    if [ "${JAVA_MAJOR:-0}" -lt 17 ]; then
        JDK17="$(ls -d /usr/lib/jvm/java-1[7-9]-openjdk* /usr/lib/jvm/java-2[0-9]-openjdk* 2>/dev/null | head -1 || true)"
        if [ -z "$JDK17" ] && [ "$HOST_OS" = Darwin ] && [ -x /usr/libexec/java_home ]; then
            JDK17="$(/usr/libexec/java_home -v 17+ 2>/dev/null || true)"
        fi
        if [ -n "$JDK17" ]; then
            export JAVA_HOME="$JDK17"
            export PATH="$JAVA_HOME/bin:$PATH"
            echo "[INFO] 기본 java가 ${JAVA_MAJOR}이라 JAVA_HOME을 17+로 지정: $JDK17"
        else
            echo "[ERROR] gradle은 JVM 17+ 필요 (현재 ${JAVA_MAJOR}) — 'bash gui/setup.bash' 실행"
            exit 1
        fi
    fi
    if [ -z "${ANDROID_HOME:-}" ]; then
        for cand in /opt/android-sdk "$APP_DIR/../3rdparty/android-sdk" "$HOME/android-sdk" \
                    "$HOME/Library/Android/sdk" "$HOME/Android/Sdk" \
                    "${LOCALAPPDATA:-}/Android/Sdk" "$HOME/AppData/Local/Android/Sdk"; do
            [ "$cand" = "/Android/Sdk" ] && continue
            if [ -d "$cand" ]; then export ANDROID_HOME="$cand"; break; fi
        done
    fi
    [ -n "${ANDROID_HOME:-}" ] || { echo "[ERROR] Android SDK 없음 (ANDROID_HOME)"; exit 1; }

    if [ -d android ] && [ "$(cat android/.rbq-stamp 2>/dev/null)" != "$PREBUILD_STAMP" ]; then
        echo "[INFO] android/가 다른 경로/설정에서 생성됨 — 재생성 (경로 전환 또는 app.json 변경)"
        rm -rf android
    fi
    if [ ! -d android ]; then
        echo "[INFO] android/ 없음 — expo prebuild 실행..."
        npx expo prebuild --platform android --no-install
        echo "$PREBUILD_STAMP" > android/.rbq-stamp
    fi
    sync_version_name android/app/build.gradle
    echo "[INFO] 시뮬 워커 자산 동기화 → android_asset/mujoco"
    npm run mujoco:sync
    rm -rf android/app/src/main/assets/mujoco
    mkdir -p android/app/src/main/assets
    cp -r public/mujoco android/app/src/main/assets/mujoco
    ABI_ARG=()
    [ -n "${RBQ_APK_ABIS:-}" ] && ABI_ARG=("-PreactNativeArchitectures=$RBQ_APK_ABIS")
    echo "[INFO] APK 빌드 (gradle assembleRelease${RBQ_APK_ABIS:+, ABI $RBQ_APK_ABIS})..."
    (cd android && ./gradlew assembleRelease --console=plain ${ABI_ARG[@]+"${ABI_ARG[@]}"})
    cp android/app/build/outputs/apk/release/app-release.apk \
       "$OUT_DIR/rbq-controller-${APP_VERSION}.apk"
    echo "✅ APK: $OUT_DIR/rbq-controller-${APP_VERSION}.apk"
fi

if $BUILD_DESKTOP; then
    SKIP_WEB_ARG=()
    $BUILD_WEB && SKIP_WEB_ARG=(--skip-web)
    case "$HOST_OS" in
        Linux) CONTROLLER_BIN_DIR="$OUT_DIR" bash scripts/linux-package.bash ${SKIP_WEB_ARG[@]+"${SKIP_WEB_ARG[@]}"} ;;
        MINGW*|MSYS*|CYGWIN*) CONTROLLER_BIN_DIR="$OUT_DIR" bash scripts/win-package.bash ${SKIP_WEB_ARG[@]+"${SKIP_WEB_ARG[@]}"} ;;
        *) echo "[WARN] 데스크탑 앱은 리눅스·윈도우만 — 건너뜀($HOST_OS)" ;;
    esac
fi

if $BUILD_IOS; then
    if [ "$HOST_OS" != Darwin ]; then
        echo "[ERROR] --ios는 macOS + Xcode에서만 가능"; exit 1
    fi
    need pod "iOS 빌드 (CocoaPods)"
    need xcodebuild "iOS 빌드 (Xcode)"
    if [ -d ios ] && [ "$(cat ios/.rbq-stamp 2>/dev/null)" != "$PREBUILD_STAMP" ]; then
        echo "[INFO] ios/가 다른 경로/설정에서 생성됨 — 재생성"
        rm -rf ios
    fi
    echo "[INFO] 시뮬 워커 자산 동기화"
    npm run mujoco:sync
    if [ -d ios ] && ! grep -qs mujoco ios/*.xcodeproj/project.pbxproj; then
        echo "[INFO] ios/ 에 시뮬 자산 참조 없음 — 재생성"
        rm -rf ios
    fi
    if [ ! -d ios ]; then
        echo "[INFO] ios/ 없음 — expo prebuild 실행..."
        npx expo prebuild --platform ios --no-install
        echo "$PREBUILD_STAMP" > ios/.rbq-stamp
    fi
    IOS_APP_DIR=$(ls -d ios/*/ 2>/dev/null | grep -vE "Pods|build|\.xcodeproj|\.xcworkspace" | head -1)
    if [ -n "$IOS_APP_DIR" ]; then
        rm -rf "${IOS_APP_DIR}mujoco" && cp -r public/mujoco "${IOS_APP_DIR}mujoco"
    fi
    RN_ART_CACHE="${RBQ_RN_ARTIFACT_CACHE:-$HOME/.cache/rbq/rn-artifacts}"
    RN_ART_DIRS="ReactNativeCore-artifacts ReactNativeDependencies-artifacts hermes-engine-artifacts"
    for d in $RN_ART_DIRS; do
        mkdir -p "$RN_ART_CACHE/$d" "ios/Pods/$d"
        cp -n "$RN_ART_CACHE/$d/"*.tar.gz "ios/Pods/$d/" 2>/dev/null || true
    done
    (cd ios && pod install)
    for d in $RN_ART_DIRS; do
        cp -n "ios/Pods/$d/"*.tar.gz "$RN_ART_CACHE/$d/" 2>/dev/null || true
    done
    WS="$(ls -d ios/*.xcworkspace | head -1)"
    SCHEME="$(basename "$WS" .xcworkspace)"
    echo "[INFO] iOS 시뮬레이터 빌드 (xcodebuild, scheme: $SCHEME)..."
    xcodebuild -workspace "$WS" -scheme "$SCHEME" -configuration Release \
        -sdk iphonesimulator -derivedDataPath ios/build \
        CODE_SIGNING_ALLOWED=NO build | tail -5
    APP_BUNDLE="$(ls -d ios/build/Build/Products/Release-iphonesimulator/*.app | head -1)"
    (cd "$(dirname "$APP_BUNDLE")" && zip -qry "$OUT_DIR/rbq-controller-${APP_VERSION}-ios-sim.zip" "$(basename "$APP_BUNDLE")")
    echo "✅ iOS(시뮬레이터): $OUT_DIR/rbq-controller-${APP_VERSION}-ios-sim.zip"
fi

echo ""
echo "빌드 완료 — 산출물 ($OUT_DIR):"
ls -lh "$OUT_DIR" | tail -n +2
[ -f "$OUT_DIR/README.txt" ] && echo "설치/실행 방법: $OUT_DIR/README.txt" || true

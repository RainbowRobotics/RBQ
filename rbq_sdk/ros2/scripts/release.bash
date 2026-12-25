#!/usr/bin/env bash
# rbq_msgs → RainbowRobotics/rbq_ros2 (the repo ros/rosdistro reads). Why and the bloom step: .github/CICD.md "ROS 2 (rbq_ros2)".
set -euo pipefail
export GIT_TERMINAL_PROMPT=0

REPO=https://github.com/RainbowRobotics/rbq_ros2.git
PKG=rbq_msgs
DRY=0
[[ "${1:-}" == "--dry-run" ]] && DRY=1

ROOT="$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)"
VERSION="${RBQ_VERSION:-}"; VERSION="${VERSION#v}"
[[ "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "❌ RBQ_VERSION '${RBQ_VERSION:-}' is not vX.Y.Z"; exit 1; }
TAG="v$VERSION"

TOK="${RBQ_ROS_TOKEN:-}"
unset RBQ_ROS_TOKEN
g() {
    if [[ -n "$TOK" ]]; then
        # shellcheck disable=SC2016
        GH_TOKEN="$TOK" git -c credential.helper= \
            -c credential.helper='!f() { echo username=x-access-token; echo "password=$GH_TOKEN"; }; f' "$@"
    else
        git "$@"
    fi
}

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
g clone -q --branch main "$REPO" "$WORK"
g -C "$WORK" fetch -q --tags origin

stamp() { sed -i "s|<version>[^<]*</version>|<version>$1</version>|" "$WORK/$PKG/package.xml"; }
published="$(grep -oP '(?<=<version>)[^<]+' "$WORK/$PKG/package.xml" | head -1)"
rsync -a --delete --exclude=build --exclude=install --exclude=log --exclude=__pycache__ \
    "$ROOT/rbq_sdk/ros2/src/$PKG/" "$WORK/$PKG/"
stamp "$published"
git -C "$WORK" add -A
if git -C "$WORK" diff --cached --quiet; then
    echo "ℹ️  $PKG unchanged since $published — nothing to publish, no bloom needed"
    exit 0
fi
stamp "$VERSION"
grep -q "<version>$VERSION</version>" "$WORK/$PKG/package.xml" || { echo "❌ version stamp failed"; exit 1; }
git -C "$WORK" add -A
git -C "$WORK" --no-pager diff --cached --stat

if git -C "$WORK" rev-parse -q --verify "refs/tags/$TAG" >/dev/null; then
    echo "❌ $TAG is already on rbq_ros2 with different content — a released version is never rewritten"
    exit 1
fi
if ((DRY)); then
    echo "[DRY_RUN] would commit, tag $TAG and push to $REPO"
    exit 0
fi
git -C "$WORK" -c user.name="RBQ release" -c user.email="rbq.support@rainbow-robotics.com" \
    commit -q -m "sync: $PKG $VERSION from RBQ"
git -C "$WORK" -c user.name="RBQ release" -c user.email="rbq.support@rainbow-robotics.com" \
    tag -a "$TAG" -m "Release $TAG"
g -C "$WORK" push --atomic origin main "refs/tags/$TAG"
echo "✅ $PKG $VERSION → $REPO ($TAG) — run .github/scripts/ros2_bloom.bash next"
[[ -n "${GITHUB_OUTPUT:-}" ]] && echo "ros2_bloom_due=1" >> "$GITHUB_OUTPUT"
exit 0
